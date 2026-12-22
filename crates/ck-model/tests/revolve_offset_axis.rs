//! A half-disc revolved around an axis slightly offset from its straight diameter (`2e-5 mm`)
//! must stay a spindle/torus rather than snapping to a sphere, preserving its exact volume.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

#[test]
fn offset_halfdisc_revolve_does_not_snap_to_sphere() {
    let off = 2e-5_f64;
    let r = 15.0_f64;
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"plane","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1],"id":"F1"}},
{{"type":"sketch","plane":{{"kind":"feature","id":"F1"}},"points":[
  {{"id":"p0","x":{off},"y":0}},
  {{"id":"p1","x":{off},"y":30}},
  {{"id":"c","x":{off},"y":15}},
  {{"id":"a0","x":0,"y":0,"fixed":true}},
  {{"id":"a1","x":0,"y":30}}
],"entities":[
  {{"id":"e1","type":"line","p1":"p1","p2":"p0"}},
  {{"id":"e2","type":"arc","c":"c","p1":"p0","p2":"p1"}},
  {{"id":"ax","type":"line","p1":"a0","p2":"a1","construction":true}}
],"constraints":[],"id":"F2"}},
{{"op":"newBody","body":"A","type":"revolve","sketch":"F2","axis":"ax","end":"blind","angle":360,"id":"F3"}}]}}"#
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "errors: {:?}", res.errors);
    let b = ex.body.as_ref().unwrap();
    let v = ck_topo::mass::mass_props(b).volume;
    let pi = std::f64::consts::PI;
    // Pappus: centroid of right half-disc is at x = off + 4r/(3*pi), area = pi*r^2/2
    let want = 2.0 * pi * (off + 4.0 * r / (3.0 * pi)) * (0.5 * pi * r * r);
    let sphere = 4.0 / 3.0 * pi * r * r * r;
    assert!((v - want).abs() < 1e-6 * want, "got {v}, want {want} (sphere={sphere})");
    assert!((v - sphere).abs() > 0.01, "snapped to sphere: {v}");
}
