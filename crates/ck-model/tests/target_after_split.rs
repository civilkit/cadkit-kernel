//! A cut or add with `target {body}` on a body an earlier cut split in pieces. Every piece keeps the body's name (a body is the
//! set of lumps with its name), so the target is all of them: a cut cuts each piece it reaches, an add joins the tool once.
//! The target lumps used to take the tool one at a time: an add was joined to each piece (the tool counted once per piece),
//! a cut that took a whole piece away failed (`cutRemovedBody`), and the pieces lost the name. Volumes are analytic (boxes
//! with integer sides), and the result is checked by the volumes of its lumps.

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

/// The wall [0,100] x [0,30] x [0,3] named `wall`, a block [200,210] x [0,10] x [0,10] named `other`, and a cut of the ring
/// between [10,90] x [10,20] and [12,88] x [12,18] (four bars, one feature each), which leaves the island [12,88] x [12,18]
/// floating: the wall is two pieces, 6600 and 1368 (9000 less 1032), both named `wall`.
fn split_wall() -> String {
    [
        extrude(1, &[rect(0.0, 100.0, 0.0, 30.0)], "newBody", 3.0, r#","body":"wall""#),
        extrude(2, &[rect(200.0, 210.0, 0.0, 10.0)], "newBody", 10.0, r#","body":"other""#),
        extrude(11, &[rect(10.0, 90.0, 10.0, 12.0)], "cut", 10.0, ""),
        extrude(12, &[rect(10.0, 90.0, 18.0, 20.0)], "cut", 10.0, ""),
        extrude(13, &[rect(10.0, 12.0, 12.0, 18.0)], "cut", 10.0, ""),
        extrude(14, &[rect(88.0, 90.0, 12.0, 18.0)], "cut", 10.0, ""),
    ]
    .join(",")
}

fn then(feature: String) -> Run {
    run(&format!("{},{feature}", split_wall()))
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-3
}

fn near_all(got: &[f64], want: &[f64]) -> bool {
    got.len() == want.len() && got.iter().zip(want).all(|(a, b)| near(*a, *b))
}

#[test]
fn the_ring_cut_leaves_the_wall_in_two_named_pieces() {
    let r = run(&split_wall());
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[1368.0, 6600.0]), "{:?}", r.lumps());
    assert!(near_all(&r.volumes_of("other"), &[1000.0]), "{:?}", r.lumps());
}

#[test]
fn a_targeted_cut_cuts_every_piece_it_reaches() {
    // [40,60] x [5,25]: 960 of the wall (400 less the 80 the ring took, 3 high): 600 of the frame, 360 of the island, which
    // falls in two halves of 504
    let r = then(extrude(20, &[rect(40.0, 60.0, 5.0, 25.0)], "cut", 10.0, r#","target":{"body":"wall"}"#));
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[504.0, 504.0, 6000.0]), "{:?}", r.lumps());
    assert!(near_all(&r.volumes_of("other"), &[1000.0]), "{:?}", r.lumps());
    assert!(near(r.volume(), 8008.0), "{}", r.volume());
}

#[test]
fn a_targeted_cut_that_reaches_only_the_floating_piece_cuts_it() {
    // [40,60] x [13,17] lies inside the island: 240 out of it, a window; the frame is not touched
    let r = then(extrude(20, &[rect(40.0, 60.0, 13.0, 17.0)], "cut", 10.0, r#","target":{"body":"wall"}"#));
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[1128.0, 6600.0]), "{:?}", r.lumps());
    assert!(near_all(&r.volumes_of("other"), &[1000.0]), "{:?}", r.lumps());
}

#[test]
fn a_cut_without_a_target_reaches_every_piece_too() {
    // the same cut as the targeted one, through the path that aims a cut at each named body in turn
    let r = then(extrude(20, &[rect(40.0, 60.0, 5.0, 25.0)], "cut", 10.0, ""));
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[504.0, 504.0, 6000.0]), "{:?}", r.lumps());
    assert!(near(r.volume(), 8008.0), "{}", r.volume());
}

#[test]
fn a_targeted_add_joins_the_tool_once() {
    // [40,60] x [5,25] x [0,10] (4000) over both pieces: it shares 960 with the wall and joins the island to the frame
    let r = then(extrude(20, &[rect(40.0, 60.0, 5.0, 25.0)], "add", 10.0, r#","target":{"body":"wall"}"#));
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[11008.0]), "{:?}", r.lumps());
    assert!(near_all(&r.volumes_of("other"), &[1000.0]), "{:?}", r.lumps());
    assert!(near(r.volume(), 12008.0), "{}", r.volume());
}

#[test]
fn a_targeted_add_on_one_piece_leaves_the_other_and_adds_no_copy() {
    // [0,5] x [0,30] x [0,10] (1500) on the frame alone, 450 shared
    let r = then(extrude(20, &[rect(0.0, 5.0, 0.0, 30.0)], "add", 10.0, r#","target":{"body":"wall"}"#));
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[1368.0, 7650.0]), "{:?}", r.lumps());
    assert!(near(r.volume(), 10018.0), "{}", r.volume());
}

#[test]
fn an_add_aimed_at_two_bodies_joins_them_with_one_tool() {
    // [95,205] x [0,5] x [0,10] (5500) reaches the frame (75 shared) and the block (250 shared): one lump of the frame, the
    // tool and the block (it keeps the name of the older body), the island as it was
    let r = then(extrude(20, &[rect(95.0, 205.0, 0.0, 5.0)], "add", 10.0, r#","target":[{"body":"wall"},{"body":"other"}]"#));
    r.clean();
    assert!(near(r.volume(), 7968.0 + 1000.0 + 5500.0 - 75.0 - 250.0), "{}: {:?}", r.volume(), r.lumps());
    assert!(near_all(&r.volumes_of("wall"), &[1368.0, 6600.0 + 1000.0 + 5500.0 - 75.0 - 250.0]), "{:?}", r.lumps());
}

#[test]
fn a_targeted_cut_the_tool_misses_is_cut_no_effect_and_changes_nothing() {
    let r = then(extrude(20, &[rect(40.0, 60.0, 40.0, 50.0)], "cut", 10.0, r#","target":{"body":"wall"}"#));
    assert!(r.errors().iter().any(|e| e == "F20:cutNoEffect"), "{:?}", r.errors());
    assert!(near_all(&r.volumes_of("wall"), &[1368.0, 6600.0]), "{:?}", r.lumps());
}

#[test]
fn a_target_by_a_face_of_the_floating_piece_cuts_that_piece_alone() {
    // F13.S.e0_1 is the island's left wall (the right side of the bar [10,12] x [12,18]): a face only the island has
    let r = then(extrude(20, &[rect(40.0, 60.0, 5.0, 25.0)], "cut", 10.0, r#","target":{"face":"F13.S.e0_1"}"#));
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[504.0, 504.0, 6600.0]), "{:?}", r.lumps());
}

#[test]
fn before_the_rules_for_pieces_the_largest_piece_keeps_the_name_and_takes_the_target() {
    let r = run_legacy(&split_wall());
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[6600.0]) && near_all(&r.volumes_of(""), &[1368.0]), "{:?}", r.lumps());
    let r = run_legacy(&format!("{},{}", split_wall(), extrude(20, &[rect(40.0, 60.0, 5.0, 25.0)], "cut", 10.0, r#","target":{"body":"wall"}"#)));
    r.clean();
    assert!(near_all(&r.volumes_of("wall"), &[6000.0]) && near_all(&r.volumes_of(""), &[1368.0]), "{:?}", r.lumps());
}

/// A hexagon (pointy top, flats vertical) `flat` across the flats, centred at (cx, cy).
fn hexagon(cx: f64, cy: f64, flat: f64) -> Vec<(f64, f64)> {
    let r = flat / 3f64.sqrt();
    (0..6).map(|k| {
        let a = std::f64::consts::PI / 6.0 + k as f64 * std::f64::consts::PI / 3.0;
        (cx + r * a.cos(), cy + r * a.sin())
    }).collect()
}

/// A cell wall in small: the wall [0,W] x [0,127] x [0,3] named `wall` (with a block named `other` beside it when `other`),
/// then a staggered grid of 25 mm hexagons (pitch 25.8, rows 22.2) whose first column overhangs the wall's left edge, cut
/// through; the cut leaves a piece apart from the wall (with these offsets a chip of about 12 mm² at the lower left corner,
/// between the first hexagon of row 0, which overhangs the left and the lower edge, and the corner), which comes first in
/// lump order.
fn hex_wall(other: bool) -> String {
    let mut hexes = vec![];
    for r in 0..6 {
        for c in 0..HEX_COLS {
            let cx = HEX_X0 + c as f64 * 25.8 + if r % 2 == 1 { 12.9 } else { 0.0 };
            hexes.push(hexagon(cx, HEX_Y0 + r as f64 * 22.2, 25.0));
        }
    }
    let mut v = vec![extrude(1, &[rect(0.0, HEX_W, 0.0, 127.0)], "newBody", 3.0, r#","body":"wall""#)];
    if other {
        v.push(extrude(2, &[rect(300.0, 310.0, 0.0, 10.0)], "newBody", 10.0, r#","body":"other""#));
    }
    v.push(extrude(10, &hexes, "cut", 10.0, ""));
    v.join(",")
}

const HEX_W: f64 = 100.0;
const HEX_COLS: usize = 4;
const HEX_X0: f64 = 8.0;
const HEX_Y0: f64 = 13.5;

/// A cut and an add with `target {body:"wall"}` on the hexagon wall in the part with two bodies, against the same feature on
/// the wall alone without a target (the whole-body boolean): the named pieces after them must have the volume the wall alone
/// has, less the unnamed pieces of the base (which the tools must not reach). Returns the base.
fn hex_cut_and_add(go: fn(&str) -> Run, slot: Vec<(f64, f64)>, plate: Vec<(f64, f64)>) -> Run {
    let base = go(&hex_wall(true));
    base.clean();
    let wall0: f64 = base.volumes_of("wall").iter().sum();
    let loose: f64 = base.volumes_of("").iter().sum();
    let cut = go(&format!("{},{}", hex_wall(true), extrude(20, std::slice::from_ref(&slot), "cut", 10.0, r#","target":{"body":"wall"}"#)));
    cut.clean();
    let alone = go(&format!("{},{}", hex_wall(false), extrude(20, &[slot], "cut", 10.0, "")));
    alone.clean();
    let got: f64 = cut.volumes_of("wall").iter().sum();
    assert!((got + loose - alone.volume()).abs() < 1e-6 * wall0, "targeted {got} + {loose} vs alone {}", alone.volume());
    assert!(got < wall0 - 1.0, "{got} of {wall0}");
    assert!(near_all(&cut.volumes_of("other"), &[1000.0]), "{:?}", cut.lumps());
    let add = go(&format!("{},{}", hex_wall(true), extrude(20, std::slice::from_ref(&plate), "add", 10.0, r#","target":{"body":"wall"}"#)));
    add.clean();
    let alone = go(&format!("{},{}", hex_wall(false), extrude(20, &[plate], "add", 10.0, "")));
    alone.clean();
    let got: f64 = add.volumes_of("wall").iter().sum();
    assert!((got + loose - alone.volume()).abs() < 1e-6 * wall0, "targeted {got} + {loose} vs alone {}", alone.volume());
    assert!(near_all(&add.volumes_of("other"), &[1000.0]), "{:?}", add.lumps());
    base
}

#[test]
fn a_hexagon_cell_wall_with_a_floating_piece_takes_a_targeted_cut_and_add_on_every_piece() {
    let base = run(&hex_wall(true));
    assert!(base.volumes_of("wall").len() >= 2 && base.volumes_of("").is_empty(), "every piece is the wall: {:?}", base.lumps());
    // a slot and a plate across the left edge, over the chip: the chip is cut and joined as the rest of the wall is
    hex_cut_and_add(run, rect(-5.0, 30.0, 0.0, 127.0), rect(-5.0, 40.0, 0.0, 127.0));
}

#[test]
fn before_the_rules_for_pieces_a_target_whose_name_sits_on_a_chip_is_refused() {
    // a document without bodyRules 2: the hexagon cut gives the name to one piece only, the first, which here is the chip at
    // the corner and not the wall; a cut or an add by the name is refused (ambiguousBody, the pieces as candidates) and
    // changes nothing, rather than act on the chip
    let base = run_legacy(&hex_wall(true));
    base.clean();
    let (named, loose) = (base.volumes_of("wall"), base.volumes_of(""));
    assert!(named.len() == 1 && loose.iter().any(|v| *v > named[0]), "the name is on a piece smaller than another: {:?}", base.lumps());
    for (op, poly) in [("cut", rect(40.0, 60.0, 0.0, 127.0)), ("add", rect(40.0, 65.0, 0.0, 127.0))] {
        let r = run_legacy(&format!("{},{}", hex_wall(true), extrude(20, &[poly], op, 10.0, r#","target":{"body":"wall"}"#)));
        assert_eq!(r.errors(), vec!["F20:ambiguousBody".to_string()], "{op}");
        let p = ck_json::Json::Obj(r.result.errors[0].error.params.clone()).to_string();
        assert!(p.contains("candidates") && p.contains("bodyRules"), "{p}");
        assert!((r.volume() - base.volume()).abs() < 1e-9 * base.volume(), "{op}: nothing changes");
    }
    // the same document under the current rules takes the target (every piece is the wall)
    let r = run(&format!("{},{}", hex_wall(true), extrude(20, &[rect(40.0, 60.0, 0.0, 127.0)], "cut", 10.0, r#","target":{"body":"wall"}"#)));
    r.clean();
}
