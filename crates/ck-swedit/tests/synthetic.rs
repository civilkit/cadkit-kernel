//! Round trips on bodies made in-test: a part document is regenerated, its faces are tagged with the feature that
//! made them (as a SolidWorks file tags them), the history is read back from the tagged body and the rebuilt body
//! must match the original.

use ck_json::Json;
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::{rebuild_history, Status, Tagged};

fn feats(src: &str) -> Vec<Json> {
    match ck_json::parse(src).unwrap() {
        Json::Arr(a) => a,
        _ => panic!("array expected"),
    }
}

/// A SolidWorks-style feature list for our document: id = the number of `F<n>`, type from ours.
fn sw_features(fs: &[Json]) -> Vec<SwFeature> {
    let mut out = vec![];
    for f in fs {
        let id: i64 = f.get_str("id").unwrap()[1..].parse().unwrap();
        let ty = f.get_str("type").unwrap();
        let cut = f.get_str("op") == Some("cut");
        let (kind, name, dims): (&str, String, Vec<(&str, f64)>) = match ty {
            "sketch" => ("Sketch", format!("Sketch{id}"), vec![]),
            "plane" => ("Plane", format!("Plane{id}"), vec![]),
            "extrude" if cut => ("Extrusion", format!("Cut-Extrude{id}"), f.get_f64("depth").map(|d| vec![("D1", d)]).unwrap_or_default()),
            "extrude" => ("Boss-Extrude", format!("Boss-Extrude{id}"), f.get_f64("depth").map(|d| vec![("D1", d)]).unwrap_or_default()),
            "fillet" => ("Fillet", format!("Fillet{id}"), vec![("D1", f.get_f64("radius").unwrap())]),
            "chamfer" => ("Chamfer", format!("Chamfer{id}"), vec![("D1", f.get_f64("distance").unwrap())]),
            "hole" => ("HoleWizard", format!("Hole{id}"), vec![("Hole Dia.", f.get_f64("diameter").unwrap())]),
            "shell" => ("Shell", format!("Shell{id}"), vec![("D1", f.get_f64("thickness").unwrap())]),
            t => panic!("{t}"),
        };
        out.push(SwFeature { id, name, kind: kind.into(), dims: dims.into_iter().map(|(n, v)| SwDim { name: n.into(), text: v.to_string(), value: Some(v) }).collect() });
    }
    out
}

struct Res {
    out: ck_swedit::Outcome,
    types: Vec<String>,
}

fn run(src: &str) -> Res {
    let fs = feats(src);
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "original regen errors {errs:?}");
    let body = body.expect("body");
    // our shell keeps the original names on its inner faces; SolidWorks tags them with the shell feature: here a
    // face with a vertex strictly inside the body's box is an inner face
    let shell_id: Option<i64> = fs.iter().find(|f| f.get_str("type") == Some("shell")).map(|f| f.get_str("id").unwrap()[1..].parse().unwrap());
    let (lo, hi) = body.bbox();
    let on_box = |p: ck_geom::Vec3| [(p.x, lo.x, hi.x), (p.y, lo.y, hi.y), (p.z, lo.z, hi.z)].iter().any(|(v, a, b)| (v - a).abs() < 1e-6 || (v - b).abs() < 1e-6);
    let tag: Vec<Option<i64>> = body
        .face_ids()
        .map(|fid| {
            let f = body.face(fid);
            let inner = body.face_edges(fid).iter().any(|&e| !on_box(body.vertex(body.edge(e).v0).p) || !on_box(body.vertex(body.edge(e).v1).p));
            if shell_id.is_some() && inner {
                shell_id
            } else {
                f.name.feature[1..].parse().ok()
            }
        })
        .collect();
    let mut tags = vec![vec![]; body.faces.len()];
    for (i, fid) in body.face_ids().enumerate() {
        if let Some(t) = tag[i] {
            tags[fid.idx()] = vec![(t, 0)];
        }
    }
    let sw = sw_features(&fs);
    let t = Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: None };
    let out = rebuild_history(&t);
    let types = out.features.iter().map(|f| f.get_str("type").unwrap().to_string()).collect();
    Res { out, types }
}

fn assert_exact(r: &Res) {
    let o = &r.out;
    let steps: Vec<String> = o.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    assert!(o.fallback.is_none(), "fallback: {:?}\nsteps: {steps:#?}\nfeatures: {}", o.fallback, ck_json::to_string(&Json::Arr(o.features.clone())));
    let v = o.verify.as_ref().unwrap();
    assert!(v.exact, "not exact: rel {} area {} bbox {}\nsteps: {steps:#?}\nfeatures: {}", v.rel, v.area_rel, v.bbox_dev, ck_json::to_string(&Json::Arr(o.features.clone())));
    assert!(o.steps.iter().all(|s| s.status == Status::Rebuilt), "{steps:#?}");
}

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":-30,"y":-20},{"id":"p2","x":30,"y":-20},{"id":"p3","x":30,"y":20},{"id":"p4","x":-30,"y":20}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

#[test]
fn plain_box() {
    let r = run(&format!("[{BOX}]"));
    assert_exact(&r);
    assert_eq!(r.types, ["sketch", "extrude"]);
}

#[test]
fn boss_and_pocket_on_a_box() {
    // a round boss on the top, a rectangular blind pocket into the boss, a through slot in the base
    let src = format!(
        r#"[{BOX},
        {{"type":"sketch","id":"F3","plane":{{"kind":"face","id":"F2.C1"}},"points":[{{"id":"c","x":5,"y":3}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":12}}],"constraints":[]}},
        {{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":8}},
        {{"type":"sketch","id":"F5","plane":{{"kind":"face","id":"F4.C1"}},"points":[{{"id":"p1","x":2,"y":0}},{{"id":"p2","x":8,"y":0}},{{"id":"p3","x":8,"y":4}},{{"id":"p4","x":2,"y":4}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"blind","depth":5}},
        {{"type":"sketch","id":"F7","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":-25,"y":-15}},{{"id":"p2","x":-15,"y":-15}},{{"id":"p3","x":-15,"y":15}},{{"id":"p4","x":-25,"y":15}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F8","op":"cut","sketch":"F7","end":"through","flip":true}}]"#
    );
    let r = run(&src);
    assert_exact(&r);
    assert_eq!(r.out.steps.len(), 4);
}

#[test]
fn fillet_chamfer_and_hole() {
    let src = format!(
        r#"[{BOX},
        {{"type":"fillet","id":"F3","radius":3,"edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[0,-20,10]}},{{"faces":["F2.C1","F2.S.e3"],"at":[0,20,10]}}]}},
        {{"type":"chamfer","id":"F4","chamferType":"equal","distance":2,"edges":[{{"faces":["F2.C0","F2.S.e2"],"at":[30,0,0]}}]}},
        {{"type":"sketch","id":"F5","plane":{{"kind":"face","id":"F2.C1"}},"points":[{{"id":"k","x":5,"y":3}},{{"id":"k2","x":-10,"y":3}}],"entities":[{{"id":"pt1","type":"point","p":"k"}},{{"id":"pt2","type":"point","p":"k2"}}],"constraints":[]}},
        {{"type":"hole","id":"F6","sketch":"F5","kind":"simple","diameter":6,"end":"through"}},
        {{"type":"sketch","id":"F7","plane":{{"kind":"face","id":"F2.C1"}},"points":[{{"id":"k","x":20,"y":-5}}],"entities":[{{"id":"pt1","type":"point","p":"k"}}],"constraints":[]}},
        {{"type":"hole","id":"F8","sketch":"F7","kind":"simple","diameter":4,"end":"blind","depth":6,"tip":true}}]"#
    );
    let r = run(&src);
    assert_exact(&r);
    assert!(r.types.iter().filter(|t| *t == "hole").count() == 2, "{:?}", r.types);
}

#[test]
fn shelled_box() {
    let src = format!(r#"[{BOX},{{"type":"shell","id":"F3","faces":["F2.C1"],"thickness":1.5}}]"#);
    let r = run(&src);
    assert_exact(&r);
    assert!(r.types.contains(&"shell".to_string()));
}

#[test]
fn oblique_extrusion() {
    // a boss on a frame plane that is no standard plane
    let src = r#"[{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0.8,0.6]},
    {"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"p1","x":-10,"y":-10},{"id":"p2","x":10,"y":-10},{"id":"p3","x":10,"y":10},{"id":"p4","x":-10,"y":10}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"}],"constraints":[]},
    {"type":"extrude","id":"F3","op":"add","sketch":"F2","end":"blind","depth":7}]"#;
    let r = run(src);
    assert_exact(&r);
    assert_eq!(r.types, ["plane", "sketch", "extrude"]);
}

#[test]
fn unsupported_feature_falls_back() {
    ck_swedit::imported::recognise(false); // (what the history alone gives: the shape is not read instead)
    // a wrap is not read back: the file keeps its plain solid and says why
    let src = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":10,"y":0},{"id":"p3","x":10,"y":5},{"id":"p4","x":0,"y":5}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"},{"id":"e5","type":"line","p1":"p4","p2":"p1","construction":true}],"constraints":[]},
    {"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"e5","angle":360}]"#;
    let fs = feats(src);
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    let body = body.unwrap();
    let tags: Vec<Vec<(i64, i64)>> = body.faces.iter().map(|_| vec![(2, 0)]).collect();
    let sw = vec![SwFeature { id: 1, name: "Sketch1".into(), kind: "Sketch".into(), dims: vec![] }, SwFeature { id: 2, name: "Wrap1".into(), kind: "Wrap".into(), dims: vec![] }];
    let out = rebuild_history(&Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: None });
    assert!(out.fallback.as_deref().unwrap().contains("Wrap"), "{:?}", out.fallback);
    assert_eq!(out.steps[0].status, Status::Unsupported);
    assert!(out.body.is_none());
}

#[test]
fn through_cut_whose_mouth_a_later_chamfer_trimmed() {
    // the cut's walls end where the chamfer starts, short of the plate's top face: the cut must still start at the top
    // face (not at the wall's end, which would leave a ceiling over the hole and no edge for the chamfer to find)
    let src = format!(
        r#"[{BOX},
        {{"type":"sketch","id":"F3","plane":{{"kind":"face","id":"F2.C1"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":5}}],"constraints":[]}},
        {{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"through"}},
        {{"type":"chamfer","id":"F5","chamferType":"equal","distance":1.5,"edges":[{{"faces":["F2.C1","F4.S.e1"],"at":[5,0,10]}}]}}]"#
    );
    let r = run(&src);
    assert_exact(&r);
    let cut = r.out.features.iter().find(|f| f.get_str("op") == Some("cut")).expect("cut");
    assert_eq!(cut.get_str("end"), Some("through"));
}

#[test]
fn open_profile_cut_with_ledge_and_step() {
    // a through cut whose profile runs off the plate on the open side: the ledge (y=5) and the step down to the floor
    // (y=-5) have walls, the far wall (x=15) runs on past the ledge's line. The ledge must not be carried across the plate
    // to meet that wall (a closed cut that leaves the plate above the ledge standing)
    let src = format!(
        r#"[{BOX},
        {{"type":"sketch","id":"F3","plane":{{"kind":"face","id":"F2.C1"}},"points":[{{"id":"p1","x":-40,"y":5}},{{"id":"p2","x":-10,"y":5}},{{"id":"p3","x":0,"y":-5}},{{"id":"p4","x":15,"y":-5}},{{"id":"p5","x":15,"y":30}},{{"id":"p6","x":-40,"y":30}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p5"}},{{"id":"e5","type":"line","p1":"p5","p2":"p6"}},{{"id":"e6","type":"line","p1":"p6","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"through"}}]"#
    );
    let r = run(&src);
    assert_exact(&r);
}

#[test]
fn blind_cut_open_past_the_plate_edge() {
    // a blind cut whose profile runs off the plate's edge: the open side is closed through air, not across the plate
    let src = format!(
        r#"[{BOX},
        {{"type":"sketch","id":"F3","plane":{{"kind":"face","id":"F2.C1"}},"points":[{{"id":"p1","x":20,"y":10}},{{"id":"p2","x":40,"y":10}},{{"id":"p3","x":40,"y":30}},{{"id":"p4","x":20,"y":30}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":4}}]"#
    );
    let r = run(&src);
    assert_exact(&r);
}

#[test]
fn hole_open_into_a_tunnel_under_a_roof() {
    // a block with a tunnel cut through it; a hole drilled up through the floor opens into the tunnel. It is open at
    // both ends, yet no through-all hole: that would cut the roof over the tunnel too. It reads back as a blind hole
    // down to its exit
    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| {
        (
            format!(r#"{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}"#),
            (1..=4).map(|i| format!(r#"{{"id":"e{i}","type":"line","p1":"p{i}","p2":"p{}"}}"#, i % 4 + 1)).collect::<Vec<_>>().join(","),
        )
    };
    let (bp, be) = rect(-30.0, -20.0, 30.0, 20.0);
    // the right plane's sketch x is world -z: the tunnel runs along x, y -8..8, z 10..35
    let (tp, te) = rect(-35.0, -8.0, -10.0, 8.0);
    let src = format!(
        r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{bp}],"entities":[{be}],"constraints":[]}},
        {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":40}},
        {{"type":"plane","id":"F3","mode":"offset","base":{{"kind":"std","id":"right"}},"offset":-30}},
        {{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{tp}],"entities":[{te}],"constraints":[]}},
        {{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"through","flip":true}},
        {{"type":"sketch","id":"F6","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"k","x":0,"y":0}}],"entities":[{{"id":"pt1","type":"point","p":"k"}}],"constraints":[]}},
        {{"type":"hole","id":"F7","sketch":"F6","kind":"simple","diameter":6,"end":"blind","depth":10,"flip":true}}]"#
    );
    let r = run(&src);
    assert_exact(&r);
    let hole = r.out.features.iter().find(|f| f.get_str("type") == Some("hole")).expect("hole");
    assert_eq!(hole.get_str("end"), Some("blind"), "{}", ck_json::to_string(hole));
}

fn notch_src(r: f64) -> String {
    format!(r#"[
        {{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":{r}}}],"constraints":[]}},
        {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":3}},
        {{"type":"plane","id":"F3","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":3}},
        {{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p1","x":2.852118065,"y":17.527243231}},{{"id":"p2","x":0.40129344,"y":13.744142883}},{{"id":"p3","x":6.293576681,"y":12.612330967}},{{"id":"p4","x":-0.40129344,"y":13.744142883}},{{"id":"p5","x":0,"y":0}},{{"id":"p6","x":-2.852118065,"y":17.527243231}},{{"id":"p7","x":-6.293576681,"y":12.612330967}}],"entities":[{{"type":"arc","id":"e1","c":"p3","p1":"p1","p2":"p2"}},{{"type":"arc","id":"e2","c":"p5","p1":"p2","p2":"p4"}},{{"type":"arc","id":"e3","c":"p7","p1":"p4","p2":"p6"}},{{"type":"line","id":"e4","p1":"p6","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"through"}}]"#)
}

#[test]
fn notch_with_arc_flanks_open_at_a_round_rim() {
    // a disc with a notch cut through its rim: the notch's two flanks are arcs that run on out of the disc, so the
    // profile's closing (through air, outside the rim) leaves each arc along its tangent; the closing by a chord would
    // leave a sliver of the rim standing
    for r in [15.5, 16.5] {
        assert_exact(&run(&notch_src(r)));
    }
}

/// A slit through a washer: the cut leaves its two walls only, on parallel planes facing each other, so no face of it
/// is a cap and the walls' planes give no direction. It runs along the washer's axis: the one direction the faces the
/// walls end on (the two flats, the bore and the rim) share.
#[test]
fn slit_through_a_washer() {
    let src = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c","r":10},{"id":"e2","type":"circle","c":"c","r":6}],"constraints":[]},
        {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":2},
        {"type":"sketch","id":"F3","plane":{"kind":"face","id":"F2.C1"},"points":[{"id":"p1","x":4,"y":-0.5},{"id":"p2","x":12,"y":-0.5},{"id":"p3","x":12,"y":0.5},{"id":"p4","x":4,"y":0.5}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"}],"constraints":[]},
        {"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"through"}]"#;
    let r = run(src);
    assert_exact(&r);
    assert_eq!(r.out.steps.len(), 2);
}

/// A cut that takes what lies outside its profile (SolidWorks' "flip side to cut"): a hexagon cut round the upper part
/// of a turned bar. The walls face away from the hexagon; the rebuilt cut gets an outer rectangle past the bar.
#[test]
fn cut_outside_a_hexagon() {
    let src = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c","r":10}],"constraints":[]},
        {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},
        {"type":"sketch","id":"F3","plane":{"kind":"face","id":"F2.C1"},"points":[{"id":"c","x":0,"y":0},{"id":"h1","x":8.000000000000,"y":4.618802153517},{"id":"h2","x":0.000000000000,"y":9.237604307034},{"id":"h3","x":-8.000000000000,"y":4.618802153517},{"id":"h4","x":-8.000000000000,"y":-4.618802153517},{"id":"h5","x":-0.000000000000,"y":-9.237604307034},{"id":"h6","x":8.000000000000,"y":-4.618802153517}],"entities":[{"id":"e1","type":"line","p1":"h1","p2":"h2"},{"id":"e2","type":"line","p1":"h2","p2":"h3"},{"id":"e3","type":"line","p1":"h3","p2":"h4"},{"id":"e4","type":"line","p1":"h4","p2":"h5"},{"id":"e5","type":"line","p1":"h5","p2":"h6"},{"id":"e6","type":"line","p1":"h6","p2":"h1"},{"id":"e7","type":"circle","c":"c","r":12}],"constraints":[]},
        {"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":6}]"#.to_string();
    let r = run(&src);
    assert_exact(&r);
    assert!(r.out.steps[1].note.contains("outside of the profile"), "{}", r.out.steps[1].note);
}

/// A slot that runs out through a round wall at 45 degrees to the axes, off its middle: the slot's walls end at the wall
/// short of its crest between them, and the rebuilt cut must still clear the crest.
#[test]
fn slot_off_the_middle_of_a_round_wall_across_the_axes() {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let o = 30.0 * h;
    let src = format!(
        r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":50}}],"constraints":[]}},
        {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}},
        {{"type":"plane","id":"F3","mode":"frame","origin":[{o},0,{o}],"xDir":[0,1,0],"yDir":[{h},0,{}]}},
        {{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p1","x":5,"y":-7}},{{"id":"p2","x":30,"y":-7}},{{"id":"p3","x":30,"y":4}},{{"id":"p4","x":5,"y":4}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"through"}}]"#,
        -h
    );
    let r = run(&src);
    assert_exact(&r);
    assert_eq!(r.out.steps.len(), 2);
}

/// The top edges of a block rounded as wide as its upright edges are already: the round follows the arcs at the corners,
/// where it is a piece of a ball.
#[test]
fn round_along_corners_as_wide_as_itself() {
    let up: Vec<String> = [("e1", "e2", 30, -20), ("e2", "e3", 30, 20), ("e3", "e4", -30, 20), ("e4", "e1", -30, -20)]
        .iter()
        .map(|(a, b, x, y)| format!(r#"{{"faces":["F2.S.{a}","F2.S.{b}"],"at":[{x},5,{}]}}"#, -y))
        .collect();
    let h = 1.0 - std::f64::consts::FRAC_1_SQRT_2;
    let side = [("e1", 0, 20), ("e2", 30, 0), ("e3", 0, -20), ("e4", -30, 0)].iter().map(|(a, x, z)| format!(r#"{{"faces":["F2.C1","F2.S.{a}"],"at":[{x},10,{z}]}}"#));
    let arcs = [(30.0 - h, 20.0 - h), (30.0 - h, h - 20.0), (h - 30.0, h - 20.0), (h - 30.0, 20.0 - h)];
    let arc = arcs.iter().enumerate().map(|(i, (x, z))| format!(r#"{{"faces":["F2.C1","F3.B{i}"],"at":[{x},10,{z}]}}"#));
    let top: Vec<String> = side.chain(arc).collect();
    let src = format!(
        r#"[{BOX},{{"type":"fillet","id":"F3","radius":1,"edges":[{}]}},{{"type":"fillet","id":"F4","radius":1,"edges":[{}]}}]"#,
        up.join(","),
        top.join(",")
    );
    let r = run(&src);
    assert_exact(&r);
    assert!(r.out.steps[2].note.contains("8 edge(s)"), "{}", r.out.steps[2].note);
}

/// A cut across the top of a bar with a round side that leaves a tilted floor and no wall: the floor's outline bulges past its
/// corners and past the middle of the arc between them, and the rebuilt cut must take the bulge too.
#[test]
fn tilted_floor_on_a_round_bar() {
    let (s, c) = 20f64.to_radians().sin_cos();
    let src = format!(
        r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":-10,"y":-8}},{{"id":"p2","x":10,"y":-8}},{{"id":"p3","x":14,"y":4}},{{"id":"p4","x":-10,"y":4}},{{"id":"c","x":6,"y":0}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"arc","c":"c","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}},
        {{"type":"plane","id":"F3","mode":"frame","origin":[0,20,0],"xDir":[1,0,0],"yDir":[0,{s},{}]}},
        {{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p1","x":-60,"y":-60}},{{"id":"p2","x":60,"y":-60}},{{"id":"p3","x":60,"y":60}},{{"id":"p4","x":-60,"y":60}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"through","flip":true}}]"#,
        -c
    );
    let r = run(&src);
    assert_exact(&r);
}

/// A gusset between a leaning wall and the plate on top of it: two of its sides show, the other two lie on the wall and under
/// the plate. The two that show run nearly along the line between their loose ends, and an outline closed with that line is a
/// sliver of the gusset.
#[test]
fn gusset_between_a_leaning_wall_and_a_plate() {
    for (lean, foot) in [(0.0, 5.0), (2.0, 5.0), (-2.0, 12.0)] {
        // (the wall: 4 thick, 60 high, its face leaning by `lean` degrees; the plate on top 4 thick)
        let x = |y: f64| 4.0 + (60.0 - y) * f64::to_radians(lean).tan();
        let src = format!(
            r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{},"y":0}},{{"id":"p3","x":4,"y":60}},{{"id":"p4","x":40,"y":60}},{{"id":"p5","x":40,"y":64}},{{"id":"p6","x":0,"y":64}}],
                "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p5"}},{{"type":"line","id":"e5","p1":"p5","p2":"p6"}},{{"type":"line","id":"e6","p1":"p6","p2":"p1"}}],"constraints":[]}},
            {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}},
            {{"type":"plane","id":"F3","mode":"frame","origin":[0,0,10],"xDir":[1,0,0],"yDir":[0,1,0]}},
            {{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p1","x":2,"y":61}},{{"id":"p2","x":2,"y":{foot}}},{{"id":"p3","x":{},"y":{foot}}},{{"id":"p4","x":30,"y":54}},{{"id":"p5","x":30,"y":61}}],
                "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p5"}},{{"type":"line","id":"e5","p1":"p5","p2":"p1"}}],"constraints":[]}},
            {{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":5}}]"#,
            x(0.0),
            x(foot)
        );
        let r = run(&src);
        assert_exact(&r);
        let boss = r.out.steps.iter().find(|s| s.name == "Boss-Extrude5").unwrap();
        println!("lean {lean}: {}", boss.note);
    }
}
