//! A pointed cone whose tip pokes a hair into a block, joined to it: one body. The plane cuts the tip off on a circle
//! 0.75 d in radius (d the depth), including d = 1e-4 near the origin.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

fn run(depth: f64, at: [f64; 3]) -> (Vec<String>, f64, usize) {
    let [x, y, z] = at;
    // cone: base radius 15 at z, apex at z + 20; block 60 x 40 x 25 from z + 20 - depth up
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"plane","mode":"frame","origin":[{x},{y},{z}],"xDir":[0,1,0],"yDir":[0,0,1],"id":"F1"}},
{{"type":"sketch","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":15,"y":0}},{{"id":"p3","x":0,"y":20}},{{"id":"a1","x":0,"y":0,"fixed":true}},{{"id":"a2","x":0,"y":20}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p1"}},{{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}}],"constraints":[],"id":"F2"}},
{{"op":"newBody","body":"A","type":"revolve","sketch":"F2","axis":"ax","end":"blind","angle":360,"id":"F3"}},
{{"op":"add","target":[{{"body":"A"}}],"type":"box","center":[{x},{y},{}],"size":[60,40,25],"id":"F4"}}]}}"#,
        z + 20.0 - depth + 12.5
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| e.error.describe()).collect();
    let b = ex.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty(), "depth {depth}: invalid body");
    (errs, ck_topo::mass::mass_props(b).volume, b.num_lumps())
}

#[test]
fn cone_tip_a_hair_into_a_block_is_one_body() {
    let pi = std::f64::consts::PI;
    let mut bad = vec![];
    for at in [[0.0_f64, 0.0, 0.0], [30.0, 20.0, 0.0], [1000.0, -2000.0, 500.0]] {
        for depth in [1e-4, 1e-3, 0.5] {
            let (errs, v, lumps) = run(depth, at);
            // cone + block - the tip inside the block (height depth, radius 0.75 depth)
            let want = 1500.0 * pi + 60000.0 - pi * (0.75 * depth).powi(2) * depth / 3.0;
            eprintln!("apex depth {depth} at {at:?}: {errs:?} lumps {lumps} {v} want {want}");
            if !errs.is_empty() || lumps != 1 || (v - want).abs() > 1e-9 * want {
                bad.push(format!("depth {depth} at {at:?}: {errs:?} lumps {lumps} {v} want {want} ({:e})", v - want));
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
