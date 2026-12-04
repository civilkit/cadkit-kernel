//! `split` of a plain block by a reference plane offset from a standard plane, both halves kept as named bodies
//! (what an import of a split-body feature writes), and the features that typically follow on the halves: a fillet on
//! one half, a combine that joins them again, a mirror of the whole part.
//!
//! The block: 184 x 77 on the top plane (x -92..92, z -38.5..38.5), 165 up (y 0..165).
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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

fn run(features: &str) -> (Body, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"bodyRules":2,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone().expect("a body"), r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect())
}

const BLOCK: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"constraints":[],
  "points":[{"id":"a","x":-92,"y":-38.5},{"id":"b","x":92,"y":-38.5},{"id":"c","x":92,"y":38.5},{"id":"d","x":-92,"y":38.5}],
  "entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},
              {"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}]},
  {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":165}"#;

const W: f64 = 184.0;
const D: f64 = 77.0;
const H: f64 = 165.0;

fn split_by(std: &str) -> String {
    format!(
        r#"{BLOCK},{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"{std}"}},"offset":35}},
        {{"type":"split","id":"F3","plane":{{"kind":"feature","id":"P1"}},"names":["Body A","Body B"]}}"#
    )
}

fn named(b: &Body, name: &str) -> Body {
    let l = b.lump_ids().find(|&l| b.lump(l).name.as_deref() == Some(name)).unwrap_or_else(|| panic!("no body {name}"));
    ck_ops::interference::extract_lump(b, l)
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn clean(b: &Body) {
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-7 * b.abs().max(1.0)
}

#[test]
fn a_block_split_by_an_offset_reference_plane_gives_two_named_bodies_of_the_right_volumes() {
    // (std plane, volume of the half below the plane, of the half above)
    for (std, below, above) in [
        ("front", W * (38.5 + 35.0) * H, W * (38.5 - 35.0) * H),
        ("right", (92.0 + 35.0) * D * H, (92.0 - 35.0) * D * H),
        ("top", W * D * 35.0, W * D * (H - 35.0)),
    ] {
        let (b, errs) = run(&split_by(std));
        assert!(errs.is_empty(), "{std}: {errs:?}");
        clean(&b);
        assert_eq!(b.num_lumps(), 2, "{std}");
        let (a, bb) = (named(&b, "Body A"), named(&b, "Body B"));
        assert!(close(vol(&a), below), "{std}: {} vs {below}", vol(&a));
        assert!(close(vol(&bb), above), "{std}: {} vs {above}", vol(&bb));
        assert!(close(vol(&b), W * D * H), "{std}: {}", vol(&b));
        // each half is a box: six faces
        assert_eq!(a.num_faces(), 6, "{std}");
        assert_eq!(bb.num_faces(), 6, "{std}");
    }
}

#[test]
fn the_halves_take_a_fillet_and_join_again() {
    let base = split_by("front");
    let (b, _) = run(&base);
    // the thin half's cut face (z = 35) and the block's top cap (y = 165) meet along x at (0, 165, 35)
    let thin = named(&b, "Body B");
    let cut = thin
        .face_ids()
        .find(|&f| matches!(thin.face(f).surface, ck_geom::surface::Surface::Plane { .. }) && (thin.planar_normal(f).z.abs() - 1.0).abs() < 1e-9 && {
            let e = thin.face_edges(f)[0];
            (thin.vertex(thin.edge(e).v0).p.z - 35.0).abs() < 1e-9
        })
        .map(|f| thin.face_id_str(f))
        .expect("the cut face");
    let fil = format!(r#"{base},{{"type":"fillet","id":"F4","radius":1,"edges":[{{"faces":["{cut}","F2.C1"],"at":[0,165,35]}}]}}"#);
    let (b, errs) = run(&fil);
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 2);
    let loss = (1.0 - std::f64::consts::PI / 4.0) * W;
    assert!(close(vol(&named(&b, "Body B")), W * 3.5 * H - loss), "{}", vol(&named(&b, "Body B")));
    assert!(close(vol(&named(&b, "Body A")), W * 73.5 * H));
    // joined again: one body of the block's volume less the round
    let join = format!(r#"{fil},{{"type":"combine","id":"F5","op":"union","target":{{"body":"Body A"}},"tools":[{{"body":"Body B"}}]}}"#);
    let (b, errs) = run(&join);
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 1);
    assert!(close(vol(&b), W * D * H - loss), "{}", vol(&b));
}

#[test]
fn a_mirror_of_the_split_part_doubles_both_halves() {
    // mirror in the plane x = 92 (the block's end, which the split cut in two): each half is joined to its own image, the
    // two halves stay two bodies with their names
    let base = format!(
        r#"{},{{"type":"plane","id":"P2","mode":"offset","base":{{"kind":"std","id":"right"}},"offset":92}},{{"type":"mirror","id":"F4","body":true,"plane":{{"kind":"feature","id":"P2"}}}}"#,
        split_by("front")
    );
    let (b, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert!(close(vol(&b), 2.0 * W * D * H), "{}", vol(&b));
    assert_eq!(b.num_lumps(), 2);
    assert!(close(vol(&named(&b, "Body A")), 2.0 * W * 73.5 * H));
    assert!(close(vol(&named(&b, "Body B")), 2.0 * W * 3.5 * H));
}
