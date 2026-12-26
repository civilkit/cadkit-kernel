//! Other paths that pick a lump of a body an earlier cut split in pieces: a fillet picked on one piece (the blend acts on
//! the lump of its picks, `blends::on_lump_of_picks`) and a `target {face}` by the name of a face the cut split (extrude
//! cut, `combine` cut). The pieces of a split face are numbered (`F1.C1~1`, `F1.C1~2`); the old name selects every piece.
//! Each case is checked on both pieces, so a pick that lands on the other piece shows in the volume.

#![allow(dead_code)]

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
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

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn volume(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }
    /// (name, volume) of every lump, from `massProps {bodies:true}`, sorted by name then volume.
    fn lumps(&self) -> Vec<(String, f64)> {
        let j = ck_topo::mass::mass_props_json(self.body.as_ref().unwrap(), true, None);
        let mut v: Vec<(String, f64)> = j
            .get("bodies")
            .and_then(|b| b.as_arr())
            .unwrap()
            .iter()
            .map(|b| (b.get_str("name").unwrap_or("").to_string(), b.get("volume").and_then(|v| v.as_f64()).unwrap()))
            .collect();
        v.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.partial_cmp(&b.1).unwrap()));
        v
    }
    fn volumes_of(&self, name: &str) -> Vec<f64> {
        self.lumps().into_iter().filter(|l| l.0 == name).map(|l| l.1).collect()
    }
    /// No errors, a valid body, and the volume of the whole equal to the sum of its lumps' volumes (each counted on its own).
    fn clean(&self) {
        assert!(self.errors().is_empty(), "{:?}", self.errors());
        let b = self.body.as_ref().unwrap();
        assert!(ck_check::validate(b, 1e-6).is_empty(), "invalid result");
        let sum: f64 = self.lumps().iter().map(|l| l.1).sum();
        assert!((sum - self.volume()).abs() < 1e-6 * self.volume().max(1.0), "lumps {sum} vs whole {}", self.volume());
    }
}

/// A document under the current body rules (`bodyRules` 2: every piece of a body keeps its name).
fn run(features: &str) -> Run {
    run_doc(&format!(r#"{{"format":"ck-part","version":1,"bodyRules":2,"features":[{features}]}}"#))
}

/// A document written before those rules (no `bodyRules`): one piece of a body that a cut split keeps the name.
fn run_legacy(features: &str) -> Run {
    run_doc(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#))
}

fn run_doc(src: &str) -> Run {
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.brep.body.clone() }
}

/// A sketch on the top plane of closed polygons.
fn poly_sketch(id: &str, polys: &[Vec<(f64, f64)>]) -> String {
    let (mut pts, mut ents) = (vec![], vec![]);
    for (k, p) in polys.iter().enumerate() {
        for (i, (x, y)) in p.iter().enumerate() {
            pts.push(format!(r#"{{"id":"p{k}_{i}","x":{x},"y":{y}}}"#));
            let j = (i + 1) % p.len();
            ents.push(format!(r#"{{"type":"line","id":"e{k}_{i}","p1":"p{k}_{i}","p2":"p{k}_{j}"}}"#));
        }
    }
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, pts.join(","), ents.join(","))
}

fn rect(x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<(f64, f64)> {
    vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

/// An extrude of `polys` (sketch `S<id>`, feature `F<id>`), `depth` up from the top plane; a cut goes up too (`flip`).
fn extrude(id: u32, polys: &[Vec<(f64, f64)>], op: &str, depth: f64, extra: &str) -> String {
    let flip = if op == "cut" { r#","flip":true"# } else { "" };
    format!(
        r#"{},{{"type":"extrude","id":"F{id}","op":"{op}","sketch":"S{id}","end":"blind","depth":{depth}{flip}{extra}}}"#,
        poly_sketch(&format!("S{id}"), polys)
    )
}


fn wall_and_split(extra: &str) -> String {
    // the wall [0,100] x [0,30] x [0,3] named `wall`, a block `other`, a slot [5,7] x [-1,31] through it: a chip [0,5] and the
    // rest [7,100], both named `wall`; the front side F1.S.e0_0 and the caps are split between them
    format!(
        "{},{},{}{extra}",
        extrude(1, &[rect(0.0, 100.0, 0.0, 30.0)], "newBody", 3.0, r#","body":"wall""#),
        extrude(2, &[rect(200.0, 210.0, 0.0, 10.0)], "newBody", 10.0, r#","body":"other""#),
        extrude(3, &[rect(5.0, 7.0, -1.0, 31.0)], "cut", 10.0, "")
    )
}

fn split_names_are_numbered(r: &Run) {
    let b = r.body.as_ref().unwrap();
    let names: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    assert!(names.iter().any(|n| n == "F1.C1~1") && names.iter().any(|n| n == "F1.C1~2") && !names.iter().any(|n| n == "F1.C1"), "{names:?}");
}

/// A fillet r 1 on the edge between a cap and the front side (y = 0), picked by the old face names and a point on the chip's
/// edge or on the rest's: it rounds that piece's edge only (5 (1 - pi/4) = 1.073 for the chip, 93 (1 - pi/4) = 19.958 for the
/// rest), at the bottom and at the top.
#[test]
fn a_fillet_picked_on_one_piece_rounds_that_piece() {
    let base = run(&wall_and_split(""));
    base.clean();
    split_names_are_numbered(&base);
    let k = 1.0 - std::f64::consts::FRAC_PI_4;
    for (cap, z) in [("F1.C0", 0.0), ("F1.C1", 3.0), ("F1.C1", 0.0), ("F1.C0", 3.0)] {
        for (x, len, piece) in [(2.5, 5.0, 450.0), (50.0, 93.0, 8370.0)] {
            let f = format!(r#",{{"type":"fillet","id":"F9","radius":1,"edges":[{{"faces":["{cap}","F1.S.e0_0"],"at":[{x},0,{z}]}}]}}"#);
            let r = run(&wall_and_split(&f));
            if r.errors().iter().any(|e| e.contains("missing")) {
                continue; // that cap is not at this height
            }
            r.clean();
            let got = r.volumes_of("wall");
            assert!(got.iter().any(|v| near(*v, piece - len * k)) && got.iter().any(|v| near(*v, 8820.0 - piece)), "{cap} x {x} z {z}: {:?}", r.lumps());
        }
    }
}

/// `target {face:"F1.C1"}` (a cap the cut split onto two lumps: the old name stands for both pieces) on an extrude cut and on
/// a combine cut whose tool reaches only one piece: that piece loses 60 (2 x 10 x 3), the other stays.
#[test]
fn a_target_by_a_split_face_name_reaches_the_piece_the_tool_meets() {
    for (x0, piece) in [(1.0, 450.0), (50.0, 8370.0)] {
        let poly = rect(x0, x0 + 2.0, 10.0, 20.0);
        let r = run(&wall_and_split(&format!(",{}", extrude(20, std::slice::from_ref(&poly), "cut", 10.0, r#","target":{"face":"F1.C1"}"#))));
        r.clean();
        let got = r.volumes_of("wall");
        assert!(got.iter().any(|v| near(*v, piece - 60.0)) && got.iter().any(|v| near(*v, 8820.0 - piece)), "extrude x {x0}: {:?}", r.lumps());
        let c = format!(r#",{},{{"type":"combine","id":"F21","op":"cut","target":{{"face":"F1.C1"}},"tools":[{{"body":"T"}}]}}"#, extrude(20, &[poly], "newBody", 10.0, r#","body":"T""#));
        let r = run(&wall_and_split(&c));
        r.clean();
        let got = r.volumes_of("wall");
        assert!(got.iter().any(|v| near(*v, piece - 60.0)) && got.iter().any(|v| near(*v, 8820.0 - piece)) && r.volumes_of("T").is_empty(), "combine x {x0}: {:?}", r.lumps());
    }
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-3
}
