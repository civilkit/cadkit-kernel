


use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_model::Part;
use std::f64::consts::PI;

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

pub struct Run {
    pub result: RegenResult,
    pub body: Option<ck_topo::body::Body>,
    pub volume: f64,
    pub ms: f64,
}

impl Run {
    pub fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    pub fn warning(&self, code: &str) -> Option<&regen::FeatureError> {
        self.result.warnings.iter().find(|w| w.error.code == code).map(|w| &w.error)
    }
    pub fn thread(&self, id: &str) -> &Json {
        &self.result.threads.iter().find(|t| t.0 == id).unwrap_or_else(|| panic!("no thread entry {id}: {:?}", self.result.threads)).1
    }
    pub fn faces(&self) -> Vec<String> {
        let b = self.body.as_ref().unwrap();
        let mut v: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        v.sort();
        v
    }
}

pub fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let t = std::time::Instant::now();
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let ms = t.elapsed().as_secs_f64() * 1000.0;
    let volume = ex.brep.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume);
    Run { result, body: ex.brep.body.clone(), volume, ms }
}

fn num(j: &Json, k: &str) -> f64 {
    j.get_f64(k).unwrap_or_else(|| panic!("{k} in {}", ck_json::to_string(j)))
}

/// 40 x 40 x 20 block (top-plane sketch F1 -> extrude F2).
const BLOCK: &str = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":40},{"id":"p4","x":0,"y":40}],
  "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#;

/// A through hole of diameter `d` at (20, 20) (circle `c1` of sketch F3, cut F4).
fn through_hole(d: f64) -> String {
    format!(
        r#"{BLOCK},
 {{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":20,"y":20}}],"entities":[{{"type":"circle","id":"c1","c":"c","r":{}}}],"constraints":[]}},
 {{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":0}}"#,
        d / 2.0
    )
}

/// A shaft of diameter `d`, length 30 (circle `c1` of sketch F1, extrude F2).
fn shaft(d: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"c1","c":"c","r":{}}}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}}"#,
        d / 2.0
    )
}

fn thread(extra: &str) -> String {
    format!(r#",{{"type":"thread","id":"T1",{extra}}}"#)
}


fn spec(size: &str) -> ck_model::threads::ThreadSpec {
    ck_model::threads::find("metric", size).unwrap().clone()
}

/// Volume of the full cone region at one end: external = shaft cylinder minus the frustum, internal = frustum minus bore.
fn cone_region(internal: bool, rad: f64, r_edge: f64) -> f64 {
    if internal {
        let c = r_edge - rad;
        PI * c * ((r_edge * r_edge + r_edge * rad + rad * rad) / 3.0 - rad * rad)
    } else {
        let c = rad - r_edge;
        PI * c * (rad * rad - (r_edge * r_edge + r_edge * rad + rad * rad) / 3.0)
    }
}

fn valid(r: &Run) {
    let b = r.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty(), "invalid solid");
    assert_eq!(b.num_lumps(), 1);
}

#[test]
fn external_lead_chamfer_removes_the_cone_region_at_both_ends() {
    let base = shaft(10.0);
    let f = r#""face":"F2.S.c1","standard":"metric","size":"M10","modeled":true"#;
    let plain = run(&format!("{base}{}", thread(f)));
    let none = run(&format!("{base}{}", thread(&format!(r#"{f},"end":"plain""#))));
    assert!(plain.errors().is_empty() && plain.warning("threadModelFallback").is_none(), "{:?}", plain.errors());
    assert_eq!(plain.volume, none.volume, "end plain is byte-identical to no end");
    assert_eq!(plain.faces(), none.faces());
    let ch = run(&format!("{base}{}", thread(&format!(r#"{f},"end":"chamfer""#))));
    assert!(ch.errors().is_empty(), "{:?}", ch.errors());
    assert!(ch.warning("threadEndFallback").is_none(), "{:?}", ch.result.warnings.iter().map(|w| w.error.describe()).collect::<Vec<_>>());
    assert_eq!(ch.thread("T1").get_str("end"), Some("chamfer"));
    assert!(plain.thread("T1").get_str("end").is_none());
    valid(&ch);
    let s = spec("M10");
    let region = cone_region(false, 5.0, 0.5 * s.minor_external - 0.03 * s.pitch);
    let dv = plain.volume - ch.volume;
    // the groove already took part of the crest: what the cone still removes is a share of the full region, at two ends
    assert!(dv > 0.3 * 2.0 * region && dv < 1.0 * 2.0 * region, "removed {dv} vs two cone regions {}", 2.0 * region);
}

#[test]
fn internal_countersink_at_the_mouth() {
    let base = through_hole(5.2);
    let f = r#""face":"F4.S.c1","standard":"metric","size":"M6","modeled":true"#;
    let plain = run(&format!("{base}{}", thread(f)));
    let ch = run(&format!("{base}{}", thread(&format!(r#"{f},"end":"chamfer""#))));
    assert!(ch.errors().is_empty(), "{:?}", ch.errors());
    assert!(ch.warning("threadEndFallback").is_none(), "{:?}", ch.result.warnings.iter().map(|w| w.error.describe()).collect::<Vec<_>>());
    assert_eq!(ch.thread("T1").get_str("end"), Some("chamfer"));
    valid(&ch);
    let region = cone_region(true, 2.6, 3.0);
    let dv = plain.volume - ch.volume;
    assert!(dv > 0.0 && dv < 2.0 * region * 1.001, "removed {dv} vs two cone regions {}", 2.0 * region);
}

#[test]
fn end_is_validated_and_ignored_when_cosmetic() {
    let base = shaft(10.0);
    let bad = run(&format!("{base}{}", thread(r#""face":"F2.S.c1","standard":"metric","size":"M10","modeled":true,"end":"runout""#)));
    assert!(bad.errors().iter().any(|e| e.contains("end")), "{:?}", bad.errors());
    let cos = run(&format!("{base}{}", thread(r#""face":"F2.S.c1","standard":"metric","size":"M10","end":"chamfer""#)));
    assert!(cos.errors().is_empty());
    assert_eq!(cos.volume, run(&base).volume);
    assert!(cos.thread("T1").get_str("end").is_none());
}
