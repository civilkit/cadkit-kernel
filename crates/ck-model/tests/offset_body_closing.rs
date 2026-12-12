//! `offsetBody` past a face's centre of curvature: a round that the offset closes up (its radius reached or passed) and a through
//! hole that a grow fills, against closed forms; the cases that are not built refuse with the reason and leave the model as it was.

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

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn volume(&self) -> f64 {
        ck_topo::mass::mass_props(self.body.as_ref().unwrap()).volume
    }
    fn area(&self) -> f64 {
        ck_topo::mass::mass_props(self.body.as_ref().unwrap()).area
    }
    fn valid(&self) -> bool {
        ck_check::validate(self.body.as_ref().unwrap(), 1e-6).is_empty()
    }
    fn closed_mesh(&self) -> bool {
        let b = self.body.as_ref().unwrap();
        let m = ck_tess::mesh::tessellate(b).mesh;
        ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why).is_empty()
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.brep.body.clone() }
}

fn offset(base: &str, d: f64, corners: &str) -> Run {
    run(&format!(r#"{base},{{"type":"offsetBody","id":"F9","distance":{d},"corners":"{corners}"}}"#))
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

/// Built and exactly the closed form (volume, and area when given), valid and closed when meshed.
fn exact(name: &str, r: &Run, v: f64, a: Option<f64>) {
    assert!(r.errors().is_empty(), "{name}: {:?}", r.errors());
    assert!(r.valid(), "{name}: not valid");
    assert!(r.closed_mesh(), "{name}: open mesh");
    eprintln!("{name}: volume {:.9} closed form {v:.9}; area {:.9} closed form {:?}", r.volume(), r.area(), a);
    assert!(near(r.volume(), v), "{name}: volume {} vs {v}", r.volume());
    if let Some(a) = a {
        assert!(near(r.area(), a), "{name}: area {} vs {a}", r.area());
    }
}

/// Refused by F9 with `code` and a detail containing `why`, the body left as the features before it made it (volume `v0`).
fn refused(name: &str, r: &Run, code: &str, why: &str, v0: f64) {
    let e = r.result.errors.iter().find(|e| e.feature == "F9").unwrap_or_else(|| panic!("{name}: built, volume {}", r.volume()));
    assert_eq!(e.error.code, code, "{name}: {}", e.error.describe());
    assert!(e.error.describe().contains(why), "{name}: {}", e.error.describe());
    assert!(near(r.volume(), v0), "{name}: the model changed: {} vs {v0}", r.volume());
}

/// The plate [-10, 10]^2 x [0, 4] with a hole of radius 3 through it along the z axis.
const DRILLED: &str = r#"{"type":"box","id":"F1","op":"add","center":[0,0,2],"size":[20,20,4]},{"type":"sketch","id":"S2","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","r":3,"c":"c"}],"constraints":[]},{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"throughBoth","depth":0}"#;

#[test]
fn drilled_plate_grown_sharp_by_its_hole_radius_and_past_it_fills_the_hole() {
    // every face moves d out, the hole wall onto its axis (d = 3) or past it: nothing of the hole is left, the plate is the box
    // (20 + 2d)^2 (4 + 2d) with no inner loops on its faces
    for d in [3.0, 4.5] {
        let r = offset(DRILLED, d, "sharp");
        let s = 20.0 + 2.0 * d;
        exact(&format!("drilled sharp d={d}"), &r, s * s * (4.0 + 2.0 * d), Some(2.0 * s * s + 4.0 * s * (4.0 + 2.0 * d)));
        assert_eq!(r.body.as_ref().unwrap().face_ids().count(), 6);
    }
}

/// The box a x b x c grown by d (Steiner): volume and area.
fn box_grown(a: f64, b: f64, c: f64, d: f64) -> (f64, f64) {
    (
        a * b * c + 2.0 * (a * b + b * c + c * a) * d + PI * (a + b + c) * d * d + 4.0 * PI * d * d * d / 3.0,
        2.0 * (a * b + b * c + c * a) + 2.0 * PI * (a + b + c) * d + 4.0 * PI * d * d,
    )
}

/// What one dimple over a filled hole of radius rho (grown by d >= rho) takes from the grown box: the volume over the rim's
/// disc between the grown top and the inner side of the tube of radius d about the rim (a horn torus at d = rho, a spindle
/// past it), and the area it changes (the disc of the top less, the tube's inner part more). Closed forms by integrating the
/// tube's height sqrt(d^2 - (rho - x)^2) over the disc (benchmark corpus offset/drilled-plate-grown-by-its-hole).
fn dimple(rho: f64, d: f64) -> (f64, f64) {
    let q = (d * d - rho * rho).sqrt();
    let phi = (rho / d).asin();
    let v = 2.0 * PI * (d * rho * rho / 2.0 - rho / 2.0 * (rho * q + d * d * phi) + (d * d * d - q * q * q) / 3.0);
    let a = -PI * rho * rho + 2.0 * PI * d * (rho * phi - d * (1.0 - phi.cos()));
    (v, a)
}

#[test]
fn drilled_plate_grown_round_by_its_hole_radius_and_past_it_dimples_over_the_filled_hole() {
    // The rounded offset is the rounded box less, over each end of the filled hole, the dimple the rim's tube leaves: a horn
    // torus (d = r) or a spindle torus (d > r) down to a point on the axis.
    for d in [3.0, 4.0, 4.5] {
        let r = offset(DRILLED, d, "round");
        let (v0, a0) = box_grown(20.0, 20.0, 4.0, d);
        let (dv, da) = dimple(3.0, d);
        exact(&format!("drilled round d={d}"), &r, v0 - 2.0 * dv, Some(a0 + 2.0 * da));
    }
}

#[test]
fn blind_bore_grown_past_its_radius_fills_and_dimples_over_its_mouth() {
    // the block [-10, 10]^2 x [0, 10] with a bore of radius 3 (the cut runs from the plane z = 2 down through the bottom face: a
    // bore 2 deep from the bottom, its floor at z = 2): grown by 4 the bore fills, its floor 4 + 2 above the grown bottom, past
    // the dimple's depth, so only the mouth dimples (benchmark corpus offset/blind-bored-block-grown-past-its-bore)
    let block = r#"{"type":"box","id":"F1","op":"add","center":[0,0,5],"size":[20,20,10]},{"type":"plane","id":"P1","mode":"frame","origin":[0,0,2],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"S2","plane":{"kind":"feature","id":"P1"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","r":3,"c":"c"}],"constraints":[]},{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"blind","depth":8}"#;
    let base = run(block);
    assert!(base.errors().is_empty() && near(base.volume(), 4000.0 - PI * 9.0 * 2.0), "{:?} {}", base.errors(), base.volume());
    let r = offset(block, 4.0, "round");
    let (v0, a0) = box_grown(20.0, 20.0, 10.0, 4.0);
    let (dv, da) = dimple(3.0, 4.0);
    exact("blind bore d=4", &r, v0 - dv, Some(a0 + da));
}

/// The puck: the cylinder of radius 6 on the z axis, z 0 to 10, both circular edges rounded to 2 (tori about the circles of
/// radius 4 at z = 2 and z = 8).
const PUCK: &str = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":6,"y":0},{"id":"p2","x":6,"y":10},{"id":"p3","x":0,"y":10},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"fillet","id":"F4","radius":2,"edges":[{"faces":["F3.S.e1","F3.S.e2"],"at":[6,0,0]},{"faces":["F3.S.e2","F3.S.e3"],"at":[6,0,10]}]}"#;

#[test]
fn rounded_puck_shrunk_by_and_past_its_rounds() {
    // The puck is the cylinder C of radius 4, z 2 to 8, grown by 2 (C + B2, Minkowski sum). C is convex, so shrinking C + B2 by
    // d >= 2 gives C shrunk by d - 2: the cylinder of radius 6 - d from z = d to 10 - d, its edges sharp.
    for d in [2.0, 3.0] {
        let (rr, h) = (6.0 - d, 10.0 - 2.0 * d);
        let r = offset(PUCK, -d, "round");
        exact(&format!("puck d=-{d}"), &r, PI * rr * rr * h, Some(2.0 * PI * rr * rr + 2.0 * PI * rr * h));
    }
}

/// The block [0, 20] x [0, 12] x [0, 10] with its top edge along y = 0 rounded to 2.
const FILLETED_BLOCK: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":20,"y":0},{"id":"p2","x":20,"y":12},{"id":"p3","x":0,"y":12}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},{"type":"fillet","id":"F3","radius":2,"edges":[{"faces":["F2.S.e1","F2.C1"],"at":[10,0,10]}]}"#;

#[test]
fn block_with_a_rounded_edge_shrunk_by_and_past_its_round() {
    // The round is the rolling-ball blend of the block's edge: the rounded block B is the box K with the sliver outside the
    // balls of radius 2 inside K cut off, so the points at least 2 deep in B are those at least 2 deep in K, and for d >= 2
    // B shrunk by d is K shrunk by d: the box (20 - 2d)(12 - 2d)(10 - 2d), sharp.
    let v0 = 20.0 * 12.0 * 10.0 - (4.0 - PI) * 20.0;
    let base = run(FILLETED_BLOCK);
    assert!(base.errors().is_empty() && near(base.volume(), v0), "{:?} {}", base.errors(), base.volume());
    for d in [2.0, 3.0] {
        let (a, b, c) = (20.0 - 2.0 * d, 12.0 - 2.0 * d, 10.0 - 2.0 * d);
        let r = offset(FILLETED_BLOCK, -d, "round");
        exact(&format!("filleted block d=-{d}"), &r, a * b * c, Some(2.0 * (a * b + b * c + c * a)));
    }
}

/// The plate [-10, 10]^2 x [0, 4] with a post of radius 3 on it, z 4 to 10, the concave edge at its foot rounded to 2.
const POST: &str = r#"{"type":"box","id":"F1","op":"add","center":[0,0,2],"size":[20,20,4]},{"type":"plane","id":"P1","mode":"frame","origin":[0,0,4],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"S2","plane":{"kind":"feature","id":"P1"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","r":3,"c":"c"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"S2","end":"blind","depth":6},{"type":"fillet","id":"F4","radius":2,"edges":[{"faces":["F2.S.c1","F1.C1"],"at":[3,0,4]}]}"#;

/// Volume of (plate U post) + B_d (Minkowski sum with a ball): the plate's Steiner polynomial plus the part of the grown post
/// above the grown plate's top z = 4 + d (the rest of the grown post lies within d of the plate: its section radius 3 + d is
/// inside the plate's footprint). Above z = 4 + d: the disc of radius 3 + d up to z = 10, then the post's top grown, sections
/// of radius 3 + sqrt(d^2 - u^2) for u from 0 to d.
fn post_grown_volume(d: f64) -> f64 {
    let (a, b, c) = (20.0, 20.0, 4.0);
    let plate = a * b * c + 2.0 * (a * b + b * c + c * a) * d + PI * (a + b + c) * d * d + 4.0 * PI * d * d * d / 3.0;
    plate + PI * (3.0 + d).powi(2) * (6.0 - d) + PI * (9.0 * d + 1.5 * PI * d * d + 2.0 * d * d * d / 3.0)
}

#[test]
fn post_with_a_foot_fillet_grown_by_and_past_the_fillet() {
    // The fillet is a ring round with no ends: growing by d >= 2 fills it, and the grown solid is that of the plate and post
    // without it (the complement's round vanishes as a convex round does when shrinking).
    for d in [2.0, 3.0] {
        let r = offset(POST, d, "round");
        exact(&format!("post d={d}"), &r, post_grown_volume(d), None);
    }
}

#[test]
fn inside_fillet_grown_past_its_radius_is_refused_for_its_ends() {
    // The L of benchmark corpus offset/l-block-rounded-inside-grown-past-its-round: the fillet's top and bottom arcs are convex edges
    // the grow rounds as well, and their tubes (radius 5 about arcs of radius 4) self-intersect.
    let l = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":20,"y":0},{"id":"p2","x":20,"y":5},{"id":"p3","x":5,"y":5},{"id":"p4","x":5,"y":15},{"id":"p5","x":0,"y":15}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p4"},{"type":"line","id":"e5","p1":"p4","p2":"p5"},{"type":"line","id":"e6","p1":"p5","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":8},{"type":"fillet","id":"F3","radius":4,"edges":[{"faces":["F2.S.e3","F2.S.e4"],"at":[5,5,4]}]}"#;
    let v0 = (150.0 + 16.0 * (1.0 - PI / 4.0)) * 8.0;
    for d in [4.0, 5.0] {
        let r = offset(l, d, "round");
        refused(&format!("L d={d}"), &r, "offsetBodyRoundFailed", "self-intersecting torus", v0);
    }
}

#[test]
fn ellipsoid_offset_is_refused_with_the_reason() {
    // a unit ball scaled by (6, 6, 3): an oblate spheroid, a rational B-spline with poles; its offset is no ellipsoid
    let sph = r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":1},{"type":"scale","id":"F2","factor":[6,6,3],"at":[0,0,0]}"#;
    let v0 = 4.0 / 3.0 * PI * 6.0 * 6.0 * 3.0;
    for corners in ["round", "sharp"] {
        let r = offset(sph, 1.0, corners);
        refused(&format!("ellipsoid {corners}"), &r, "moveFaceUnsupported", "closes to a point", v0);
    }
}

#[test]
fn rounded_hemisphere_shrunk_past_its_round() {
    let base = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":5,"y":0},{"id":"p2","x":0,"y":5},{"id":"c1","x":0,"y":0},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"arc","id":"e2","c":"c1","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"fillet","id":"F4","radius":1,"edges":[{"faces":["F3.S.e1","F3.S.e2"],"at":[5,0,0]}]}"#;
    let r = offset(base, -1.5, "round");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid() && r.closed_mesh());
    let want = 35.60471674068432;
    assert!((r.volume() - want).abs() < 1e-6 * want, "vol {} vs {want}", r.volume());
}
