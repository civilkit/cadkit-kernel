//! An ellipsoid (a ball under a non-uniform scale: the sphere's rational B-spline patch with its net mapped) written as STEP
//! and read back is the same solid; so are a torus stretched the same way (a patch closed in both directions) and a half of
//! one (a band on such a patch). Each is checked as a solid: valid, the right volume, and a closed mesh with triangles on
//! every face (the reader once put both legs of a seam on one side of the patch: a valid body of the right volume with no
//! triangles, or a band read as its complement with a negative volume).
use ck_json::Json;
use ck_model::features::import_step::blob_key;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

fn regen_doc(doc: &str) -> (Option<Body>, Vec<String>) {
    let part = Part::parse(doc).unwrap();
    let mut brep = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut brep);
    let say = |e: &regen::RegenError| format!("{}:{} {}", e.feature, e.error.code, ck_json::to_string(&Json::Obj(e.error.params.clone())));
    let mut errs: Vec<String> = r.errors.iter().map(say).collect();
    // an import whose solid came in as surfaces says so in a warning
    errs.extend(r.warnings.iter().filter(|w| w.error.code == "importStepParts").map(say));
    (brep.body.clone(), errs)
}

fn ellipsoid(c: [f64; 3], r: f64, f: [f64; 3]) -> Body {
    let doc = format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sphere","id":"F1","op":"add","center":[{},{},{}],"radius":{r}}},{{"type":"scale","id":"F2","factor":[{},{},{}],"at":[{},{},{}]}}]}}"#,
        c[0], c[1], c[2], f[0], f[1], f[2], c[0], c[1], c[2]
    );
    let (b, errs) = regen_doc(&doc);
    assert!(errs.is_empty(), "{errs:?}");
    b.unwrap()
}

fn round_trip(name: &str, body: &Body, want: f64) {
    let v = ck_topo::mass::mass_props(body).volume;
    assert!((v - want).abs() < 1e-7 * want, "{name}: built volume {v} vs {want}");
    let step = ck_io::step::write::try_write_step(body, name, &ck_io::step::write::StepOpts { unix_ms: 0.0 }).expect("STEP writes");
    let key = blob_key(&step);
    let step_json = ck_json::to_string(&Json::Str(step.clone()));
    let doc = format!(r#"{{"format":"ck-part","version":1,"blobs":{{"{key}":{step_json}}},"features":[{{"type":"importStep","id":"F1","blob":"{key}"}}]}}"#);
    let (b, errs) = regen_doc(&doc);
    if b.is_none() || !errs.is_empty() {
        let back = ck_io::step::read::read_step(&step);
        match &back {
            Ok(im) => {
                eprintln!("{name}: read_step faces {} parts {:?} warnings {:?}", im.body.num_faces(), im.parts, im.warnings);
                let issues = ck_check::validate(&im.body, 1e-6);
                eprintln!("{name}: read body issues {:?}", issues.iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect::<Vec<_>>());
                for f in im.body.face_ids() {
                    for &l in &im.body.face(f).loops {
                        for &c in &im.body.lp(l).coedges {
                            let e = im.body.coedge(c).edge;
                            let ed = im.body.edge(e);
                            eprintln!("  coedge {} edge {} [{}..{}] {:?}..{:?} pc {:?}", c.idx(), e.idx(), ed.t0, ed.t1, im.body.vertex(ed.v0).p, im.body.vertex(ed.v1).p, im.body.coedge(c).pcurve.as_ref().map(|p| format!("{p:?}").chars().take(200).collect::<String>()));
                        }
                    }
                }
            }
            Err(e) => eprintln!("{name}: read_step error {e:?}"),
        }
        eprintln!("{name}: STEP\n{}", &step[step.find("DATA;").unwrap_or(0)..step.len().min(step.find("DATA;").unwrap_or(0) + 5000)]);
    }
    assert!(errs.is_empty(), "{name}: {errs:?}");
    let b = b.expect("a body read back");
    let issues = ck_check::validate(&b, 1e-6);
    assert!(issues.is_empty(), "{name}: {:?}", issues.iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect::<Vec<_>>());
    let vb = ck_topo::mass::mass_props(&b).volume;
    assert!((vb - want).abs() < 1e-7 * want, "{name}: read back volume {vb} vs {want}");
    let m = ck_tess::mesh::tessellate(&b).mesh;
    assert!(!m.tri_face.is_empty(), "{name}: the body read back gives no triangles ({:?})", m.failed_why);
    let open = ck_check::tessellation::check_mesh_why(&b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{name}: {:?}", open.iter().map(|i| format!("{} {}", i.entity, i.detail)).collect::<Vec<_>>());
}

#[test]
fn small_ellipsoid_round_trips() {
    let b = ellipsoid([0.0, 0.0, 0.0], 10.0, [1.0, 1.0, 1.25]);
    round_trip("small", &b, 4.0 / 3.0 * PI * 1000.0 * 1.25);
}

#[test]
fn large_far_ellipsoid_round_trips() {
    let b = ellipsoid([100000.0, -200000.0, 50000.0], 10000.0, [1.0, 1.0, 1.25]);
    round_trip("large", &b, 5.0e12 / 3.0 * PI);
}

/// The body of `features` (no error).
fn built(features: &str) -> Body {
    let (b, errs) = regen_doc(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#));
    assert!(errs.is_empty(), "{errs:?}");
    b.unwrap()
}

const TORUS: &str = r#"{"type":"torus","id":"F1","op":"add","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8}"#;

/// 2 pi^2 R r^2 of the torus above.
fn torus_volume() -> f64 {
    2.0 * PI * PI * 30.0 * 64.0
}

#[test]
fn ellipsoid_with_three_axes_round_trips() {
    let b = ellipsoid([1.0, 2.0, 3.0], 10.0, [1.0, 2.0, 3.0]);
    round_trip("xyz", &b, 4.0 / 3.0 * PI * 1000.0 * 6.0);
}

#[test]
fn stretched_torus_round_trips() {
    // a patch closed in u and in v, bounded by both its seams: [R, S, R^-1, S^-1]
    for (f, k) in [("[1,1,2]", 2.0), ("[2,1,1]", 2.0), ("[3,0.5,1.7]", 2.55)] {
        let b = built(&format!(r#"{TORUS},{{"type":"scale","id":"F9","factor":{f},"at":[0,0,0]}}"#));
        round_trip(&format!("torus {f}"), &b, torus_volume() * k);
    }
}

#[test]
fn stretched_half_torus_round_trips() {
    // the torus cut on its equator, then stretched: a band (half the tube) on a patch closed in both directions, bounded by the
    // two equator circles and its seam (written twice). It once read back as the other half of the tube, turned inside out.
    let upper = format!(r#"{TORUS},{{"type":"box","id":"K1","op":"cut","center":[0,0,-50],"size":[200,200,100]}}"#);
    let lower = format!(r#"{TORUS},{{"type":"box","id":"K1","op":"cut","center":[0,0,50],"size":[200,200,100]}}"#);
    for (tag, base, f, k) in [("upper [2,1,1]", &upper, "[2,1,1]", 2.0), ("upper [1,1,2]", &upper, "[1,1,2]", 2.0), ("lower [2,1,1]", &lower, "[2,1,1]", 2.0)] {
        let b = built(&format!(r#"{base},{{"type":"scale","id":"F9","factor":{f},"at":[0,0,0]}}"#));
        round_trip(tag, &b, 0.5 * torus_volume() * k);
    }
}

#[test]
fn stretched_outer_torus_band_round_trips() {
    // review round 2 repro: the torus cut by a coaxial cylinder of radius 30 (the outer band, v in -pi/2..pi/2, kept as two
    // faces either side of the outer equator), then [2,1,1]. One band's rim lay on its patch's closing row; the reader put it on
    // the far side, and the loop, jumping across the patch, still enclosed an area of the right sign: it read back as 9065
    // instead of 42188.6, valid, no error. (OCCT reads the written file as 42188.6018 at 1e-9: the writer is right.)
    let outer = format!(
        r#"{TORUS},{{"type":"sketch","id":"S9","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":30}}],"constraints":[]}},{{"type":"extrude","id":"X9","op":"cut","sketch":"S9","end":"throughBoth","depth":0}}"#
    );
    let b = built(&format!(r#"{outer},{{"type":"scale","id":"F9","factor":[2,1,1],"at":[0,0,0]}}"#));
    let want = 2.0 * ck_topo::mass::mass_props(&built(&outer)).volume;
    round_trip("outer band [2,1,1]", &b, want);
}
