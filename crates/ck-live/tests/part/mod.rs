//! Small parts to drag.
#![allow(dead_code)]
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_topo::body::Body;
use std::rc::Rc;

pub type Built = Rc<Body>;

struct Ex(Brep);
impl FeatureExec for Ex {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, f: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, f)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

pub fn build(features: &str) -> Rc<Body> {
    let doc: Json = ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"upAxis":"z","name":"t","features":[{features}]}}"#)).unwrap();
    let mut ex = Ex(Brep::new());
    let r = regen::regen(&ck_model::Part::from_json(&doc).unwrap(), &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.code.to_string()).collect::<Vec<_>>());
    Rc::new(ex.0.body.unwrap())
}

/// A closed polygon with circles, as a sketch on `plane`.
pub fn sketch(id: &str, plane: &str, poly: &[(f64, f64)], circles: &[(f64, f64, f64)]) -> String {
    let n = poly.len();
    let mut p: Vec<String> = poly.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, q.0, q.1)).collect();
    p.extend(circles.iter().enumerate().map(|(i, c)| format!(r#"{{"id":"c{i}","x":{},"y":{}}}"#, c.0, c.1)));
    let mut e: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % n)).collect();
    e.extend(circles.iter().enumerate().map(|(i, c)| format!(r#"{{"type":"circle","id":"k{i}","c":"c{i}","r":{}}}"#, c.2)));
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

pub fn extrude(id: &str, op: &str, sk: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"{}","depth":{depth}}}"#, if op == "cut" { "throughBoth" } else { "blind" })
}

pub const PLATE: [(f64, f64); 4] = [(-30.0, -20.0), (30.0, -20.0), (30.0, 20.0), (-30.0, 20.0)];
