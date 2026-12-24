//! An inserted part's own result is shared by every copy of the assembly state (`Nested::body`): placing it, loading a
//! stored state and inserting it again must never change the shared geometry.
use ck_model::features::{mate, Brep, BrepSnap};
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::rc::Rc;

/// A 30 x 20 x 10 block.
const BLOCK: &str = r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":30,"y":0},{"id":"p3","x":30,"y":20},{"id":"p4","x":0,"y":20}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}]}"#;

struct Store(Vec<BrepSnap>);
impl regen::Checkpoint for Store {
    fn after(&mut self, _i: usize, _ran: bool, _state: &regen::RegenState, exec: &mut dyn regen::FeatureExec) {
        let s = exec.save(self.0.last()).unwrap();
        self.0.push(s);
    }
}

#[test]
fn placing_a_cached_part_leaves_the_shared_geometry_as_built() {
    let ins = |id: &str, o: &str, x: &str, y: &str| format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{BLOCK},"place":{{"o":{o},"x":{x},"y":{y},"z":[0,0,1]}}}}"#);
    let doc = format!(
        r#"{{"format":"ck-part","version":1,"features":[{},{}]}}"#,
        ins("I1", "[100,0,0]", "[1,0,0]", "[0,1,0]"),
        ins("I2", "[300,50,0]", "[0,1,0]", "[-1,0,0]")
    );
    let built = mate::regen_nested(&Part::parse(BLOCK).unwrap()).1.body.expect("block");

    let mut brep = Brep::new();
    let mut store = Store(vec![]);
    let res = regen::regen_from(&Part::parse(&doc).unwrap(), &RegenOpts::default(), &mut brep, None, Some(&mut store as &mut dyn regen::Checkpoint));
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());

    // the cache still holds the part where it was built, after two placements
    let cached = brep.asm.cache[0].1.body.clone().expect("cached");
    assert!(*cached == *built, "the cached part was changed by a placement");
    // every stored state shares that one copy
    for s in &store.0 {
        assert!(Rc::ptr_eq(s.asm.cache[0].1.body.as_ref().unwrap(), &cached));
    }
    // and both components are whole and where they were put
    let body = brep.body.as_ref().expect("assembly");
    let mass = ck_topo::mass::mass_props(body);
    assert!((mass.volume - 2.0 * 6000.0).abs() < 1e-6, "{}", mass.volume);
    let (lo, hi) = body.bbox();
    assert!((lo.x - 100.0).abs() < 1e-9 && (hi.x - 300.0).abs() < 1e-9 && (hi.y - 80.0).abs() < 1e-9, "{lo:?} {hi:?}");

    // a state loaded back and continued shares it too, and still leaves it as built
    let mut again = Brep::new();
    again.load(&store.0[0]);
    assert!(Rc::ptr_eq(again.asm.cache[0].1.body.as_ref().unwrap(), &cached));
    assert!(*cached == *built);
}
