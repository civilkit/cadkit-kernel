//! A cutlery handle (a loft of 13 rounded sections, narrow neck to a round end) joined to a spoon bowl, a fork head or a
//! plain box. The handle alone is valid; joined, its end cap `C1` (a 2 x 2.2 mm section about 163 mm from the origin,
//! nowhere near the other body) failed the check with LOOP_SELF_INTERSECT. The boolean rebuilds every coedge's pcurve,
//! and a B-spline edge on a plane had no exact pcurve, so it was fitted from samples with a tolerance relative to the
//! distance from the origin (1.6e-3 mm there): the fit of the small cap swung up to 26 mm off the section and crossed
//! itself. A plane B-spline's pcurve is now its control points mapped into the plane (exact, same parameter).
//! Fixtures: the documents the Sand3D importer makes of the program, and the handle on a box.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

fn regen_doc(doc: &str) -> Body {
    let part = Part::parse(doc).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<_> = res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect();
    assert!(errs.is_empty(), "{errs:?}");
    ex.0.body.expect("a body")
}

/// Every point of every cap coedge's pcurve lies on its edge (to 1e-6 mm): the image of the loop is the section itself.
fn caps_follow_their_edges(b: &Body, loft: &str) {
    for f in b.face_ids() {
        let id = b.face_id_str(f);
        if !(id == format!("{loft}.C0") || id == format!("{loft}.C1")) {
            continue;
        }
        let face = b.face(f);
        for &l in &face.loops {
            for &c in &b.lp(l).coedges {
                let e = b.edge(b.coedge(c).edge);
                let (t0, t1) = b.coedge_params(c);
                for k in 0..=400 {
                    let t = t0 + (t1 - t0) * k as f64 / 400.0;
                    let uv = b.coedge_uv(c, t, None);
                    let d = face.surface.eval(uv.x, uv.y).dist(e.curve.eval(t));
                    assert!(d < 1e-6, "{id}: pcurve {d} mm off its edge at t = {t}");
                }
            }
        }
    }
}

fn check(name: &str, doc: &str, loft: &str, vol: (f64, f64)) {
    let b = regen_doc(doc);
    let issues = ck_check::validate(&b, 1e-6);
    assert!(issues.is_empty(), "{name}: {:?}", issues.iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect::<Vec<_>>());
    caps_follow_their_edges(&b, loft);
    let v = ck_topo::mass::mass_props(&b).volume;
    assert!(v > vol.0 && v < vol.1, "{name}: volume {v}");
}

#[test]
fn handle_alone_is_valid() {
    // (5599.85 on main)
    check("handle", include_str!("fixtures/spoonloop/handle_only.ckpart.json"), "F1033", (5590.0, 5610.0));
}

#[test]
fn handle_joined_to_a_box_is_valid() {
    // box 62 x 42 x 13 = 33852 plus the part of the handle outside it (39404.33 on main, where only the cap loop was wrong)
    check("box", include_str!("fixtures/spoonloop/box_join.ckpart.json"), "F1033", (39390.0, 39420.0));
}

#[test]
fn spoon_is_valid() {
    // (8979.82 on main)
    check("spoon", include_str!("fixtures/spoonloop/spoon_full.ckpart.json"), "F1033", (8970.0, 8990.0));
}

#[test]
fn fork_is_valid() {
    // (7697 in the importer's report on main)
    check("fork", include_str!("fixtures/spoonloop/fork_full.ckpart.json"), "F2040", (7680.0, 7715.0));
}
