//! A slab 100 x 60 x 30 less a tapered pocket (a loft from the rectangle (20, 1)-(80, 50) at the top, z = 30, to
//! (30, 20)-(70, 40) at z = 10; planar walls). The pocket's front rim edge (sketch y = 1 at the top of the slab; the top plane is the XZ plane with the slab rising along world y and a sketch's y running along -z) runs into the pocket's two sloped end
//! walls, which lean toward the material the rim goes on into. A chamfer of that edge ends on the sloped walls at every depth:
//! the tool runs on past the vertices and the end walls' planes trim it (a tool squared off at the vertex cuts into the wall
//! below the top, one that runs on without the trim leaves a fin past the rim's ends).
//! Removed volume: the chamfer's triangle in (y, z) (legs `d` on the top and `d` down the front wall) swept along x between the
//! sloped end walls, whose length at height z is 30 + z (shoelace for the section's area and its first moment).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"a","x":{x0},"y":{y0}}},{{"id":"b","x":{x1},"y":{y0}}},{{"id":"c","x":{x1},"y":{y1}}},{{"id":"d","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}],"constraints":[]}}"#
    )
}

fn run(feats: &[String]) -> (Option<ck_topo::body::Body>, Vec<String>) {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, r.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect())
}

fn pocket() -> Vec<String> {
    vec![
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 100.0, 60.0),
        r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":30}"#.into(),
        r#"{"type":"plane","id":"P2","mode":"offset","base":{"kind":"std","id":"top"},"offset":30}"#.into(),
        rect("S2", r#"{"kind":"feature","id":"P2"}"#, 20.0, 1.0, 80.0, 50.0),
        r#"{"type":"plane","id":"P3","mode":"offset","base":{"kind":"std","id":"top"},"offset":10}"#.into(),
        rect("S3", r#"{"kind":"feature","id":"P3"}"#, 30.0, 20.0, 70.0, 40.0),
        r#"{"type":"loft","id":"L1","op":"cut","sketches":["S2","S3"]}"#.into(),
    ]
}

/// A pick for the edge whose middle is nearest `at`.
fn pick(b: &ck_topo::body::Body, at: [f64; 3]) -> String {
    let q = ck_geom::Vec3::new(at[0], at[1], at[2]);
    let e = b
        .edge_ids()
        .filter(|&e| b.edge_faces(e).len() == 2)
        .min_by(|&x, &y| {
            let m = |e| {
                let ed = b.edge(e);
                ed.curve.eval(0.5 * (ed.t0 + ed.t1)).dist(q)
            };
            m(x).total_cmp(&m(y))
        })
        .unwrap();
    let fs = b.edge_faces(e);
    format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), at[0], at[1], at[2])
}

fn removed(d: f64) -> f64 {
    let base = run(&pocket());
    assert!(base.1.is_empty(), "{:?}", base.1);
    let b0 = base.0.unwrap();
    let v0 = ck_topo::mass::mass_props(&b0).volume;
    assert!((v0 - 144533.333333).abs() < 1e-3, "{v0}");
    let mut feats = pocket();
    feats.push(format!(r#"{{"type":"chamfer","id":"C1","chamferType":"equal","distance":{d},"edges":[{}]}}"#, pick(&b0, [50.0, 30.0, -1.0])));
    let (b, e) = run(&feats);
    assert!(e.is_empty(), "{e:?}");
    let b = b.unwrap();
    assert!(ck_check::validate(&b, 1e-6).is_empty(), "{:?}", ck_check::validate(&b, 1e-6));
    v0 - ck_topo::mass::mass_props(&b).volume
}

#[test]
fn chamfer_half_the_rim_ends_on_the_sloped_walls() {
    let got = removed(0.5);
    assert!((got - 5.426545).abs() < 1e-3, "removed {got}");
}

#[test]
fn chamfer_as_wide_as_the_rim_ends_on_the_sloped_walls() {
    let got = removed(1.0);
    assert!((got - 21.662379).abs() < 1e-3, "removed {got}");
}
