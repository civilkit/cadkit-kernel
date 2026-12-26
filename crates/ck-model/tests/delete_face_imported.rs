//! Delete Face (`mode: "heal"`) on a part that starts from an imported body: the solid of a STEP file (faces named
//! `F1.I1F<n>`, edges with the file's tolerance) followed by a boss joined on its top. Each case deletes faces of the
//! imported body or of the boss and checks that the healed result is a valid closed solid with the expected volume.
//!
//! The imported body is a 40 x 30 x 10 slab (top at z = 10) with a R3 round along the top edge at y = 0, a 2 mm chamfer
//! along the top edge at y = 30 and a radius 5 through hole at (20, 15), written by the kernel's own STEP writer.
//! The boss is a radius 4 cylinder, 5 tall, at (8, 15) on the top face.
use ck_json::Json;
use ck_model::features::import_step::blob_key;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_geom::surface::Surface;
use ck_topo::body::{Body, FaceId};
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

fn run_doc(doc: &str) -> (Option<Body>, Vec<(String, String)>) {
    let part = Part::parse(doc).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), r.errors.iter().map(|e| (e.error.code.to_string(), e.error.describe())).collect())
}

fn run(features: &str) -> (Option<Body>, Vec<(String, String)>) {
    run_doc(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#))
}

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"p0","x":{x0}, "y":{y0}}},{{"id":"p1","x":{x1},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y1}}},{{"id":"p3","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p0","p2":"p1"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p3"}},{{"type":"line","id":"e4","p1":"p3","p2":"p0"}}]}}"#
    )
}

fn circle(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"c0","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"k0","c":"c0","r":{r}}}]}}"#)
}

const FRONT: &str = r#"{"kind":"std","id":"front"}"#;
const SLAB: f64 = 40.0 * 30.0 * 10.0;
fn round_loss() -> f64 {
    (9.0 - 9.0 * PI / 4.0) * 40.0
}
const CHAMFER_LOSS: f64 = 0.5 * 2.0 * 2.0 * 40.0;
fn hole_loss() -> f64 {
    25.0 * PI * 10.0
}
fn boss_gain() -> f64 {
    16.0 * PI * 5.0
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn clean(b: &Body) {
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let m = ck_tess::mesh::tessellate(b).mesh;
    let open = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
}

/// The STEP text of the native slab with its round, chamfer and hole.
fn step() -> String {
    let feats = format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}},
        {{"type":"fillet","id":"R1","radius":3,"edges":[{{"faces":["E1.C1","E1.S.e1"],"at":[20,0,10]}}]}},
        {{"type":"chamfer","id":"C1","distance":2,"edges":[{{"faces":["E1.C1","E1.S.e3"],"at":[20,30,10]}}]}},
        {},{{"type":"extrude","id":"H1","op":"cut","sketch":"S2","end":"through"}}"#,
        rect("S1", FRONT, 0.0, 0.0, 40.0, 30.0),
        circle("S2", r#"{"kind":"face","id":"E1.C1"}"#, 20.0, 15.0, 5.0)
    );
    let (b, errs) = run(&feats);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let want = SLAB - round_loss() - CHAMFER_LOSS - hole_loss();
    assert!((vol(&b) - want).abs() < 1e-6 * want, "{} vs {want}", vol(&b));
    ck_io::step::write_step(&b, "synthetic", &ck_io::step::StepOpts { unix_ms: 0.0 })
}

/// The part document: the imported slab, the boss on its top face, then `tail`.
fn doc(step: &str, top: &str, tail: &str) -> String {
    let key = blob_key(step);
    let s = ck_json::to_string(&Json::Str(step.to_string()));
    let boss = format!(
        r#"{},{{"type":"extrude","id":"B1","op":"add","sketch":"S3","end":"blind","depth":5}}"#,
        circle("S3", &format!(r#"{{"kind":"face","id":"{top}"}}"#), 8.0, 15.0, 4.0)
    );
    let sep = if tail.is_empty() { "" } else { "," };
    format!(r#"{{"format":"ck-part","version":1,"blobs":{{"{key}":{s}}},"features":[{{"type":"importStep","id":"F1","blob":"{key}"}},{boss}{sep}{tail}]}}"#)
}

/// Faces of `b` that pass `pick` (by surface and the face's box).
fn faces_where(b: &Body, pick: impl Fn(&Surface, ck_geom::Vec3, ck_geom::Vec3) -> bool) -> Vec<String> {
    b.face_ids()
        .filter(|&f| {
            let (lo, hi) = face_box(b, f);
            pick(&b.face(f).surface, lo, hi)
        })
        .map(|f| b.face_id_str(f))
        .collect()
}

fn face_box(b: &Body, f: FaceId) -> (ck_geom::Vec3, ck_geom::Vec3) {
    let mut lo = ck_geom::Vec3::new(f64::MAX, f64::MAX, f64::MAX);
    let mut hi = ck_geom::Vec3::new(f64::MIN, f64::MIN, f64::MIN);
    for e in b.face_edges(f) {
        let ed = b.edge(e);
        for k in 0..=8 {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0);
            lo = ck_geom::Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = ck_geom::Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
    }
    (lo, hi)
}

struct Case {
    step: String,
    top: String,
    body: Body,
}

/// The imported slab with the boss: its volume checked, the imported top face found.
fn setup() -> Case {
    let step = step();
    // the imported top face: the plane at z = 10 (found on the import alone)
    let key = blob_key(&step);
    let s = ck_json::to_string(&Json::Str(step.clone()));
    let (imp, errs) = run_doc(&format!(r#"{{"format":"ck-part","version":1,"blobs":{{"{key}":{s}}},"features":[{{"type":"importStep","id":"F1","blob":"{key}"}}]}}"#));
    assert!(errs.is_empty(), "{errs:?}");
    let imp = imp.unwrap();
    let top = faces_where(&imp, |s, lo, hi| matches!(s, Surface::Plane { .. }) && (lo.z - 10.0).abs() < 1e-6 && (hi.z - 10.0).abs() < 1e-6);
    assert_eq!(top.len(), 1, "{top:?}");
    let top = top[0].clone();
    let (b, errs) = run_doc(&doc(&step, &top, ""));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let want = SLAB - round_loss() - CHAMFER_LOSS - hole_loss() + boss_gain();
    assert!((vol(&b) - want).abs() < 1e-6 * want, "{} vs {want}", vol(&b));
    Case { step, top, body: b }
}

fn heal(c: &Case, faces: &[String]) -> (Option<Body>, Vec<(String, String)>) {
    let names: Vec<String> = faces.iter().map(|f| format!("\"{f}\"")).collect();
    run_doc(&doc(&c.step, &c.top, &format!(r#"{{"type":"deleteFace","id":"D1","faces":[{}],"mode":"heal"}}"#, names.join(","))))
}

fn healed_to(c: &Case, faces: &[String], want: f64) -> Body {
    assert!(!faces.is_empty());
    let (b, errs) = heal(c, faces);
    assert!(errs.is_empty(), "{faces:?}: {errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.num_lumps(), 1);
    assert!((vol(&b) - want).abs() < 1e-6 * want, "{faces:?}: {} vs {want}", vol(&b));
    b
}

fn is_cyl(s: &Surface, r: f64) -> bool {
    matches!(s, Surface::Cylinder { r: radius, .. } if (radius - r).abs() < 1e-6)
}

#[test]
fn deleting_the_imported_round_gives_back_the_sharp_edge() {
    let c = setup();
    let round = faces_where(&c.body, |s, _, _| is_cyl(s, 3.0));
    let want = SLAB - CHAMFER_LOSS - hole_loss() + boss_gain();
    healed_to(&c, &round, want);
}

#[test]
fn deleting_the_imported_chamfer_gives_back_the_sharp_edge() {
    let c = setup();
    // the slanted plane along y = 28..30
    let chamfer = faces_where(&c.body, |s, lo, hi| matches!(s, Surface::Plane { .. }) && lo.y > 27.9 && hi.y < 30.1 && lo.z > 7.9 && hi.z < 10.1 && hi.z - lo.z > 1.0);
    assert_eq!(chamfer.len(), 1, "{chamfer:?}");
    let want = SLAB - round_loss() - hole_loss() + boss_gain();
    healed_to(&c, &chamfer, want);
}

#[test]
fn deleting_the_imported_hole_wall_fills_the_hole() {
    let c = setup();
    let wall = faces_where(&c.body, |s, _, _| is_cyl(s, 5.0));
    let want = SLAB - round_loss() - CHAMFER_LOSS + boss_gain();
    healed_to(&c, &wall, want);
}

#[test]
fn deleting_the_boss_gives_back_the_imported_body() {
    let c = setup();
    let boss: Vec<String> = c.body.face_ids().map(|f| c.body.face_id_str(f)).filter(|n| n.starts_with("B1.")).collect();
    assert_eq!(boss.len(), 2, "{boss:?}");
    let want = SLAB - round_loss() - CHAMFER_LOSS - hole_loss();
    healed_to(&c, &boss, want);
}

#[test]
fn deleting_the_boss_cap_alone_is_refused_and_the_model_is_unchanged() {
    let c = setup();
    let (b, errs) = heal(&c, &["B1.C1".to_string()]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].0 == "healGap" || errs[0].0 == "healUnsupported", "{errs:?}");
    assert!((vol(&b.unwrap()) - vol(&c.body)).abs() < 1e-6);
}

#[test]
fn every_single_face_either_heals_to_a_valid_solid_or_is_refused() {
    let c = setup();
    let before = vol(&c.body);
    for f in c.body.face_ids() {
        let n = c.body.face_id_str(f);
        let (b, errs) = heal(&c, std::slice::from_ref(&n));
        let b = b.unwrap();
        if errs.is_empty() {
            clean(&b);
            assert_eq!(b.num_lumps(), 1, "{n}");
        } else {
            assert_eq!(errs.len(), 1, "{n}: {errs:?}");
            assert!(errs[0].0 == "healGap" || errs[0].0 == "healUnsupported", "{n}: {errs:?}");
            assert!((vol(&b) - before).abs() < 1e-6 * before, "{n}: a refusal leaves the model as it was");
        }
    }
}
