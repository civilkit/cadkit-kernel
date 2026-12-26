//! Motion studies without a table couple or a slide give the same replies as before those were added: whole `solvePoses` /
//! `sweepDriver` reply texts (FNV-1a 64) of linear `couple` relations (forward, chained, follower listed alone, both listed,
//! follower range), hinges, slots, a distance driver and a plain concentric part, taken on the code before the change.


use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

fn boxp(w: f64, d: f64, h: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{d}}},{{"id":"p4","x":0,"y":{d}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}]}}"#
    )
}
fn cylp(r: f64, h: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}]}}"#
    )
}
fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}

use ck_json::Json;
use ck_model::features::motion;

struct Run {
    body: ck_topo::body::Body,
    asm: ck_model::features::mate::Assembly,
}

fn run(features: &[String]) -> Run {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    Run { body: ex.brep.body.clone().unwrap(), asm: ex.brep.asm.clone() }
}

/// The reply text without the poses' `values` (added after the goldens were taken; `motion_drive` checks them).
fn no_values(mut s: String) -> String {
    while let Some(a) = s.find(r#","values":{"#) {
        let b = a + s[a..].find('}').unwrap();
        s.replace_range(a..=b, "");
    }
    s
}
fn fnv(s: &str) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in s.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}
fn poses_msg(poses: &[Vec<(&str, f64)>], extra: &str) -> Json {
    let ps: Vec<String> = poses.iter().map(|p| format!("{{{}}}", p.iter().map(|(k, v)| format!(r#""{k}":{v}"#)).collect::<Vec<_>>().join(","))).collect();
    ck_json::parse(&format!(r#"{{"poses":[{}]{extra}}}"#, ps.join(","))).unwrap()
}
fn deg_poses(id: &'static str, degs: impl Iterator<Item = f64>) -> Vec<Vec<(&'static str, f64)>> {
    degs.map(|d| vec![(id, d)]).collect()
}

fn couple_doc(follower_extra: &str, couples: &[String]) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F4", &cyl, r#","fixed":true,"dx":30"#),
        ins("F2", &cyl, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", &cyl, r#","dx":33,"dy":2,"dz":0"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "hinge", "F2.S.e1@F3.1", "F2.S.e1@F4.1", follower_extra),
    ];
    f.extend(couples.iter().cloned());
    f
}
fn couple(id: &str, leader: &str, follower: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"couple","leader":"{leader}","follower":"{follower}"{extra}}}"#)
}
/// A hinge (`F5`) leading a slot (`F8`) through a linear couple: a pin in a slot of a fixed box, its travel in mm per degree.
fn hinge_slot_doc() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", &boxp(40.0, 20.0, 10.0), r#","fixed":true,"dx":60"#),
        ins("F4", &cylp(2.0, 10.0), r#","dx":65,"dy":3,"dz":4"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F8", "slot", "F2.S.e1@F4.1", "F2.S.e4@F3.1", r#","b2":"F2.S.e2@F3.1","min":-8,"max":8"#),
        couple("F9", "F5", "F8", r#","ratio":0.05,"offset":-1"#),
    ]
}
fn distance_doc() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":100,"dy":7,"dz":3"#),
        mate("F3", "distance", "F2.C0@F2.1", "F2.C1@F1.1", r#","distance":5"#),
        mate("F4", "concentric", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
    ]
}

/// Whole replies of assemblies with no table couple and no slide, as (name, reply text).
fn golden_cases() -> Vec<(&'static str, String)> {
    let mut out = vec![];
    let rep = |r: &Run, m: Json| no_values(ck_json::to_string(&motion::reply(&r.body, &r.asm, &m)));
    let sw = |r: &Run, m: &str| ck_json::to_string(&motion::sweep_reply(&r.body, &r.asm, &ck_json::parse(m).unwrap()));
    let off = r#","contact":false"#;
    let r = run(&couple_doc("", &[couple("F7", "F5", "F6", r#","ratio":-0.5,"offset":10"#)]));
    out.push(("couple forward", rep(&r, poses_msg(&deg_poses("F5", [0.0, 40.0, 250.0, -90.0, 725.0].into_iter()), off))));
    out.push(("couple both listed", rep(&r, poses_msg(&[vec![("F5", 10.0), ("F6", 3.0)], vec![("F5", 20.0)]], off))));
    out.push(("couple follower alone", rep(&r, poses_msg(&[vec![("F6", 30.0)], vec![], vec![("F5", 15.0)], vec![("F6", -12.0)]], off))));
    out.push(("couple sweep", sw(&r, r#"{"driver":"F5","to":400,"steps":40,"contact":false}"#)));
    out.push(("couple sweep contact", sw(&r, r#"{"driver":"F5","to":90,"steps":10}"#)));
    let r = run(&couple_doc(r#","min":-20,"max":20"#, &[couple("F7", "F5", "F6", r#","ratio":0.5"#)]));
    out.push(("couple follower range", rep(&r, poses_msg(&deg_poses("F5", [30.0, 60.0, -10.0].into_iter()), off))));
    out.push(("couple follower range sweep", sw(&r, r#"{"driver":"F5","to":100,"tol":0.005,"contact":false}"#)));
    let r = run(&hinge_slot_doc());
    out.push(("hinge to slot", rep(&r, poses_msg(&deg_poses("F5", [0.0, 30.0, 100.0, 200.0, -60.0].into_iter()), off))));
    out.push(("hinge to slot sweep", sw(&r, r#"{"driver":"F5","to":360,"steps":36,"contact":false}"#)));
    out.push(("slot listed alone", rep(&r, poses_msg(&[vec![("F8", 2.0)], vec![("F8", -3.0)]], off))));
    let r = run(&distance_doc());
    out.push(("distance", rep(&r, poses_msg(&[vec![], vec![("F3", 20.0)], vec![("F3", 2.0)], vec![]], ""))));
    out.push(("distance sweep", sw(&r, r#"{"driver":"F3","from":5,"to":40,"steps":7}"#)));
    out
}

/// FNV-1a 64 of each reply, from the code before table couples and slides (same order as [`golden_cases`]; the two cases that
/// list a follower alone were retaken after linear couples were inverted, see their notes), taken on the CI
/// box (glibc libm; a libm that rounds trig differently in the last bit would change the printed floats, not the poses).
const GOLDEN: &[u64] = &[
    0x31901ded04458916,
    0xd7dba0fc933da87f,
    // "couple follower alone" IS the unmet case: before, F6 listed alone moved alone and F5 stayed (the couple was not met);
    // now F5 turns to (F6 - 10) / -0.5 (the leader is found from its follower). Was 0x80cdc5e73fc0ce62.
    0x5c0f5e4fd64b2074,
    0xb3c526ee1e22a658,
    0x1c40e3870fc4a062,
    0xb909067bacf128ec,
    0xe5957d93d66823d4,
    0xb0e921fb5d596471,
    0x0b71d1ec2166779a,
    // "slot listed alone" IS the unmet case too: the slot moved alone and the hinge stayed; now the hinge turns to
    // (slot + 1) / 0.05. Was 0x1e912e128187405e.
    0x879bc1a56c4120a2,
    0x220687392c65671b,
    0x1ee9c438b8bc572c,
];

#[test]
fn replies_without_a_table_or_a_slide_are_unchanged() {
    let cases = golden_cases();
    let got: Vec<u64> = cases.iter().map(|(_, s)| fnv(s)).collect();
    if std::env::var("CK_PRINT_GOLDEN").is_ok() || got.as_slice() != GOLDEN {
        for ((name, s), h) in cases.iter().zip(&got) {
            println!("GOLDEN {name}: 0x{h:016x} {}", &s[..s.len().min(600)]);
        }
    }
    assert_eq!(got.as_slice(), GOLDEN);
}
