//! Mass properties of a shaft (radius 5, 20 long) whose two flats are cut and then deleted together with deleteFace heal: the
//! side comes back as two half-cylinder faces, one of which carries the pcurve of the shared side line at u = 0 instead of
//! u = 2 pi (the other half's copy). The boundary integral then read the loop as discontinuous in the parameter plane and that
//! half counted with the wrong sign: massProps gave 523.6 (a third of the volume) for 1570.8. Pinned against the exact
//! cylinder (pi r^2 h, its area, centroid and inertia) and the tessellation's divergence volume.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

struct Exec(Brep);
impl FeatureExec for Exec {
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

fn run(src: &str) -> Body {
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    assert!(errs.is_empty(), "{errs:?}");
    ex.0.body.clone().unwrap()
}

const SRC: &str = r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":5}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20},
{"type":"plane","id":"F3","mode":"frame","origin":[0,0,-1],"xDir":[1,0,0],"yDir":[0,1,0]},
{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"p0","x":4,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":10},{"id":"p3","x":4,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},
{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":22,"flip":true},
{"type":"plane","id":"F6","mode":"frame","origin":[0,0,-1],"xDir":[1,0,0],"yDir":[0,1,0]},
{"type":"sketch","id":"F7","plane":{"kind":"feature","id":"F6"},"points":[{"id":"p0","x":-10,"y":-10},{"id":"p1","x":-4,"y":-10},{"id":"p2","x":-4,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},
{"type":"extrude","id":"F8","op":"cut","sketch":"F7","end":"blind","depth":22,"flip":true},
{"type":"deleteFace","id":"F9","faces":["F5.S.e4","F8.S.e2"],"mode":"heal"}
]}"#;

#[test]
fn shaft_two_flats_deleted_mass_props() {
    let b = run(SRC);
    let issues = ck_check::validate(&b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let (r, h) = (5.0, 20.0);
    let exact = PI * r * r * h;
    let m = ck_topo::mass::mass_props(&b);
    assert!((m.volume - exact).abs() < 1e-9 * exact, "volume {} vs {exact}", m.volume);
    let area = 2.0 * PI * r * r + 2.0 * PI * r * h;
    assert!((m.area - area).abs() < 1e-9 * area, "area {} vs {area}", m.area);
    assert!(m.com.dist(ck_geom::Vec3::new(0.0, 0.0, 10.0)) < 1e-9, "com {:?}", m.com);
    // about the centre of mass: Izz = m r^2 / 2, Ixx = Iyy = m (3 r^2 + h^2) / 12
    let (izz, ixx) = (exact * r * r / 2.0, exact * (3.0 * r * r + h * h) / 12.0);
    assert!((m.inertia[2][2] - izz).abs() < 1e-8 * izz, "Izz {} vs {izz}", m.inertia[2][2]);
    assert!((m.inertia[0][0] - ixx).abs() < 1e-8 * ixx, "Ixx {} vs {ixx}", m.inertia[0][0]);
    // every face adds a positive share from the axis (each half of the side the same)
    let rp = ck_topo::mass::ref_point_of(&b);
    let sides: Vec<f64> = b.face_ids().filter(|&f| b.face(f).surface.kind() == "cylinder").map(|f| ck_topo::mass::faces_moments(&b, &[f], rp).volume).collect();
    assert_eq!(sides.len(), 2);
    assert!((sides[0] - sides[1]).abs() < 1e-9 * exact && sides[0] > 0.0, "{sides:?}");
    // the healed body's own pcurves close up in the parameter plane (the side line of each half on that half's lap)
    for f in b.face_ids().filter(|&f| b.face(f).surface.kind() == "cylinder") {
        for &l in &b.face(f).loops {
            let cs = &b.lp(l).coedges;
            for (i, &c) in cs.iter().enumerate() {
                let n = cs[(i + 1) % cs.len()];
                let end = b.coedge(c).pcurve.as_ref().unwrap().eval(b.coedge_params(c).1);
                let start = b.coedge(n).pcurve.as_ref().unwrap().eval(b.coedge_params(n).0);
                assert!(end.dist(start) < 1e-9, "{}: pcurve gap {end:?} -> {start:?}", b.face_id_str(f));
            }
        }
    }
    // independent: the divergence volume of the tessellation (chords cut a little off the circle)
    let mesh = ck_tess::mesh::tessellate(&b).mesh;
    let mv: f64 = mesh
        .positions
        .chunks(9)
        .map(|t| {
            let p = |i: usize| ck_geom::Vec3::new(t[3 * i] as f64, t[3 * i + 1] as f64, t[3 * i + 2] as f64);
            p(0).dot(p(1).cross(p(2))) / 6.0
        })
        .sum();
    assert!((mv - exact).abs() < 5e-3 * exact, "mesh volume {mv} vs {exact}");
}
