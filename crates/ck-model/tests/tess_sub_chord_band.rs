//! Faces narrower than the display chord. A rim rounded at a radius just over the wall and then hollowed leaves an inner round
//! of 0.01 (or 2e-5) radius. The display mesh of such a face, a strip between two rims that sag by more than it is wide,
//! over-covers it by any factor, so `validate` meshes it again at its own width (`ck_tess::mesh::tessellate_check`, within a
//! budget) and holds it to the same area band as any other face. (The strip a torus cut 1e-5 beside its seam leaves is the
//! same kind of face: `torus_seam_cut.rs`, once its section is exact.) The faces' vector areas must
//! also sum to zero (`VECTOR_AREA_OPEN`) and the edges of a narrow face lie on it to 2e-4 of its width
//! (`EDGE_OFF_SURFACE`): a thin ring whose fitted rims do not close, islands over holes of another size and a narrow round
//! whose surface was moved off its edges are reported, while the exact bodies stay valid.
use ck_check::tessellation::check_mesh_why;
use ck_geom::surface::Surface;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::{Body, FaceId};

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

fn build(json: &str) -> Result<Body, String> {
    let part = Part::parse(json).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    if !res.errors.is_empty() {
        return Err(res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>().join("; "));
    }
    ex.0.body.clone().ok_or_else(|| "no body".to_string())
}

/// What the `validate` request reports: the B-rep checks and the mesh checks on the check tessellation.
fn problems(body: &Body) -> Vec<String> {
    let mut out: Vec<String> = ck_check::validate_strict(body, 1e-6).into_iter().map(|i| format!("{} {}: {}", i.code, i.entity, i.detail)).collect();
    let m = ck_tess::mesh::tessellate_check(body).mesh;
    out.extend(check_mesh_why(body, &m.positions, &m.tri_face, &m.failed, &m.failed_why).into_iter().map(|i| format!("{} {}: {}", i.code, i.entity, i.detail)));
    out
}

/// Regenerates `json`, checks the volume against `expected` (relative `rel`) and returns the problems.
fn issues(json: &str, expected: f64, rel: f64) -> Vec<String> {
    let body = build(json).unwrap();
    let v = ck_topo::mass::mass_props(&body).volume;
    assert!(((v - expected) / expected).abs() < rel, "volume {v}, expected {expected}");
    problems(&body)
}

fn cup(r: f64, h: f64, round: f64, wall: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"name":"cup","features":[
{{"id":"F1","type":"plane","name":"Plane","mode":"frame","origin":[0,0,0],"xDir":[0,1,0],"yDir":[-1,0,0],"visible":false}},
{{"id":"F2","type":"sketch","name":"A","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"c1","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c1","r":{r}}}],"constraints":[]}},
{{"id":"F3","type":"extrude","name":"A","op":"newBody","body":"A","sketch":"F2","end":"blind","depth":{h}}},
{{"id":"F4","type":"fillet","name":"Fillet","radius":{round},"edges":[{{"faces":["F3.C0","F3.S.e1"],"at":[0,{y},0]}}]}},
{{"id":"F5","type":"shell","name":"Shell","faces":["F3.C1"],"thickness":{wall}}}],"seq":6,"rollback":null,"material":"steel","counters":{{}}}}"#,
        y = -r
    )
}

/// Volume of the cup by Pappus on its half-section: cylinder radius `a`, height `h`, bottom rim rounded `rho`, hollowed to
/// `t` with the top open (the cavity's bottom rim round is `rho - t`).
fn cup_exact(a: f64, h: f64, rho: f64, t: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let removed = |a: f64, r: f64| if r > 0.0 { 2.0 * pi * r * r * ((a - r) * (1.0 - pi / 4.0) + r / 6.0) } else { 0.0 };
    let ai = a - t;
    pi * a * a * h - removed(a, rho) - (pi * ai * ai * (h - t) - removed(ai, rho - t))
}

/// Cylinder r 20 h 30, bottom rim rounded 3.01, hollowed to 3 with the top open: the inner round has radius 0.01.
/// Exact volume 38800509/10000 pi + 769647/10000 pi^2.
#[test]
fn cup_with_a_round_just_over_the_wall() {
    let pi = std::f64::consts::PI;
    let exact = 38800509.0 / 10000.0 * pi + 769647.0 / 10000.0 * pi * pi;
    assert!(((cup_exact(20.0, 30.0, 3.01, 3.0) - exact) / exact).abs() < 1e-14);
    let p = issues(&cup(20.0, 30.0, 3.01, 3.0), exact, 1e-12);
    assert!(p.is_empty(), "{p:?}");
}

/// The same at a hundredth of the size (inner round 1e-4) and with an inner round of 2e-5.
#[test]
fn small_cups_with_inner_rounds_of_1e_4_and_2e_5() {
    for (round, wall) in [(0.0301, 0.03), (0.03002, 0.03)] {
        let p = issues(&cup(0.2, 0.3, round, wall), cup_exact(0.2, 0.3, round, wall), 1e-11);
        assert!(p.is_empty(), "round {round}: {p:?}");
    }
}

/// The same at a thousand times the size with an inner round of 2e-5 (exact volume 12950687414845.434): meshed at its own
/// width the round would take two circles of 150 000 segments, past the budget of `tessellate_check`, so it keeps its
/// display mesh and is reported as before.
#[test]
fn large_cup_with_an_inner_round_of_2e_5_is_past_the_mesh_budget() {
    let json = cup(20000.0, 30000.0, 3000.00002, 3000.0);
    let p = issues(&json, 12950687414845.434029532, 1e-12);
    assert!(p.iter().any(|x| x.starts_with("TESSELLATION_OPEN")), "{p:?}");
    assert!(unchecked(&build(&json).unwrap()) > 0);
}

/// The notes of the check tessellation that a narrow face was not meshed at its own width.
fn unchecked(body: &Body) -> usize {
    ck_tess::mesh::tessellate_check(body).mesh.notes.iter().filter(|(_, t)| t.starts_with(ck_tess::mesh::NARROW_NOTE)).count()
}

/// A closed hollow cylinder r 20000 h 30000, both rims rounded 3000.00002 and shelled 3000 with no face open: its four
/// inner rounds of 2e-5 would take 100 000 samples a rim at their own width. Past the budget, they keep the display mesh
/// (which passes them, as on ci/main), the check is quick, and the mesh says which faces were not checked at their width.
#[test]
fn closed_hollow_cylinder_past_the_budget_is_judged_as_before_with_a_note() {
    let json = r#"{"format":"ck-part","version":1,"name":"closedcup","features":[
{"id":"F1","type":"plane","name":"Plane","mode":"frame","origin":[0,0,0],"xDir":[0,1,0],"yDir":[-1,0,0],"visible":false},
{"id":"F2","type":"sketch","name":"A","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c1","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c1","r":20000}],"constraints":[]},
{"id":"F3","type":"extrude","name":"A","op":"newBody","body":"A","sketch":"F2","end":"blind","depth":30000},
{"id":"F4","type":"fillet","name":"Fillet","radius":3000.00002,"edges":[{"faces":["F3.C0","F3.S.e1"],"at":[0,-20000,0]},{"faces":["F3.C1","F3.S.e1"],"at":[0,-20000,30000]}]},
{"id":"F5","type":"shell","name":"Shell","faces":[],"thickness":3000}],"seq":6,"rollback":null,"material":"steel","counters":{}}"#;
    let b = build(json).unwrap();
    let t = std::time::Instant::now();
    let p = problems(&b);
    assert!(p.is_empty(), "{p:?}");
    assert!(unchecked(&b) > 0);
    assert!(t.elapsed().as_secs_f64() < 60.0, "{:?}", t.elapsed());
}

/// Cone frustum r 30 to 21, 40 high: top rim rounded 2.0001, hollowed to 2 with the bottom open (inner round 1e-4).
#[test]
fn cone_cap_with_a_round_just_over_the_wall() {
    let json = r#"{"format":"ck-part","version":1,"name":"cap","features":[
{"id":"F1","type":"plane","name":"Plane","mode":"frame","origin":[0,0,0],"xDir":[0,1,0],"yDir":[0,0,1],"visible":false},
{"id":"F2","type":"sketch","name":"A","plane":{"kind":"feature","id":"F1"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":30,"y":0},{"id":"p3","x":21,"y":40},{"id":"p4","x":0,"y":40},{"id":"a1","x":0,"y":0,"fixed":true},{"id":"a2","x":0,"y":40}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"},{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}],"constraints":[]},
{"id":"F3","type":"revolve","name":"A","op":"newBody","body":"A","sketch":"F2","axis":"ax","end":"blind","angle":360},
{"id":"F4","type":"fillet","name":"Fillet","radius":2.0001,"edges":[{"faces":["F3.S.e2","F3.S.e3"],"at":[0,-21,40]}]},
{"id":"F5","type":"shell","name":"Shell","faces":["F3.S.e1"],"thickness":2}],"seq":6,"rollback":null,"material":"steel","counters":{}}"#;
    let p = issues(json, 14855.0858873447384306074, 1e-12);
    assert!(p.is_empty(), "{p:?}");
}

// ------------------------------------------------------------------------------------------------ bodies that must not pass

fn torus_and_sphere(op: &str, rs: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"name":"ring","features":[
{{"id":"F1","type":"torus","name":"A","op":"newBody","body":"A","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8}},
{{"id":"F2","type":"sphere","name":"B","op":"{op}","target":[{{"body":"A"}}],"center":[0,0,0],"radius":{rs}}}],"seq":3,"rollback":null,"material":"steel","counters":{{}}}}"#
    )
}

/// i-th node and weight of the n-point Gauss-Legendre rule (Newton on P_n).
fn gl(n: usize, i: usize) -> (f64, f64) {
    let p = |x: f64| {
        let (mut p0, mut p1) = (1.0, x);
        for k in 2..=n {
            let p2 = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
            p0 = p1;
            p1 = p2;
        }
        (p1, n as f64 * (x * p1 - p0) / (x * x - 1.0))
    };
    let mut x = (std::f64::consts::PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
    for _ in 0..100 {
        let (v, d) = p(x);
        x -= v / d;
        if (v / d).abs() < 1e-16 {
            break;
        }
    }
    let d = p(x).1;
    (x, 2.0 / ((1.0 - x * x) * d * d))
}

/// Torus R 30 r 8 less a concentric sphere of radius `rho` just under 38: a ring around the outer equator, of half-height h,
/// volume 2 pi int_{-h}^{h} (R^2 + 2 R sqrt(r^2 - z^2) + r^2 - rho^2) / 2 dz (Gauss-Legendre, 64 points).
fn ring_exact(rho: f64) -> f64 {
    let (rr, r) = (30.0f64, 8.0f64);
    let c = (rho * rho - rr * rr - r * r) / (2.0 * rr * r);
    let h = r * c.acos().sin();
    let f = |z: f64| 0.5 * (rr * rr + 2.0 * rr * (r * r - z * z).sqrt() + r * r - rho * rho);
    let s: f64 = (0..64).map(|i| gl(64, i)).map(|(x, w)| w * f(h * x)).sum();
    2.0 * std::f64::consts::PI * s * h
}

/// A torus less a concentric sphere 8e-5 (7e-5) under its outer radius leaves a ring 0.04 high. The fitted rims of the cut
/// leave the faces' integrals open (the volume came out 4 % to 99 % over, all checks passing): the body is reported, or
/// exact, at the origin and moved far from it.
#[test]
fn thin_ring_from_a_torus_less_a_sphere_is_exact_or_reported() {
    for rs in [37.99992, 37.99993] {
        let exact = ring_exact(rs);
        let Ok(b) = build(&torus_and_sphere("cut", rs)) else { continue };
        let v = ck_topo::mass::mass_props(&b).volume;
        let p = problems(&b);
        assert!(((v - exact) / exact).abs() < 1e-6 || !p.is_empty(), "sphere {rs}: volume {v}, exact {exact}, no issue");
        // (the same body moved 2.3e5 from the origin: the verdict does not depend on where it is)
        let mut far = b.clone();
        far.transform(&ck_core::xform::Xform::translation(ck_geom::Vec3::new(1e5, -2e5, 5e4)));
        let pf = problems(&far);
        assert!(((v - exact) / exact).abs() < 1e-6 || !pf.is_empty(), "sphere {rs} moved far: volume {v}, exact {exact}, no issue");
    }
}

/// A torus R 30 r 8 and a sphere of radius 38 touch along the outer equator: their intersection is the whole torus. A body
/// with islands over holes of another size along the equator (area 1.8e-8 over) is reported; an unreported body has the
/// torus's volume and area.
#[test]
fn torus_within_a_tangent_sphere_is_the_torus_or_reported() {
    let pi = std::f64::consts::PI;
    let Ok(b) = build(&torus_and_sphere("intersect", 38.0)) else { return };
    let p = problems(&b);
    if !p.is_empty() {
        return;
    }
    let v = ck_topo::mass::mass_props(&b).volume;
    let area: f64 = b.face_ids().map(|f| ck_topo::mass::face_integral::<1>(&b, f, 1, &|_, n| [n.len()])[0].abs()).sum();
    let (ve, ae) = (3840.0 * pi * pi, 960.0 * pi * pi);
    assert!(((v - ve) / ve).abs() < 1e-9 && ((area - ae) / ae).abs() < 1e-9, "volume {v} (exact {ve}), area {area} (exact {ae}), no issue");
}

/// The torus face with the smallest minor radius below `below`.
fn thin_torus(b: &Body, below: f64) -> Option<FaceId> {
    b.face_ids()
        .filter_map(|f| match b.face(f).surface {
            Surface::Torus { minor, .. } if minor < below => Some((f, minor)),
            _ => None,
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|x| x.0)
}

fn clear_pcurves(b: &mut Body, f: FaceId) {
    for l in b.face(f).loops.clone() {
        for c in b.lp(l).coedges.clone() {
            b.coedges[c.idx()].pcurve = None;
        }
    }
}

/// The inner round (1e-4) of the small cup given a surface that misses its edges: its minor radius 10 percent larger, or its
/// centre moved 1e-5 along the axis. The edges lie 1e-5 off it, under the plain bound there (1e-4 at 0.3 from the origin),
/// and the coarse mesh cannot tell; the closure and the narrow-face bound must report it.
#[test]
fn narrow_round_moved_off_its_edges_is_reported() {
    let base = build(&cup(0.2, 0.3, 0.0301, 0.03)).unwrap();
    assert!(problems(&base).is_empty(), "{:?}", problems(&base));
    let f = thin_torus(&base, 0.015).unwrap();
    let edits: [(&str, fn(&mut Surface)); 2] = [
        ("minor radius +10%", |s| {
            if let Surface::Torus { minor, .. } = s {
                *minor *= 1.1;
            }
        }),
        ("centre moved 1e-5", |s| {
            if let Surface::Torus { frame, .. } = s {
                frame.o = frame.o + frame.z * 1e-5;
            }
        }),
    ];
    for (what, edit) in edits {
        let mut b = base.clone();
        edit(&mut b.faces[f.idx()].surface);
        clear_pcurves(&mut b, f);
        let p = problems(&b);
        assert!(!p.is_empty(), "{what}: not reported");
    }
}

/// The 0.01 inner round of the 60 mm cup given a surface that misses its edges by 1e-4: its minor radius made 0.0101 (the
/// volume 0.103 mm3 off), or its centre moved 1e-5 along the axis; at the origin and moved 2.3e5 away. The edges lie under
/// a hundredth of the face's width (1.57e-2) off it, and the closure barely moves (U about 1e-5): the edge bound of
/// 2e-4 of the width reports it.
#[test]
fn round_of_the_large_cup_moved_off_its_edges_is_reported() {
    let base = build(&cup(20.0, 30.0, 3.01, 3.0)).unwrap();
    assert!(problems(&base).is_empty(), "{:?}", problems(&base));
    let f = thin_torus(&base, 1.0).unwrap();
    let edits: [(&str, fn(&mut Surface)); 2] = [
        ("minor radius 0.0101", |s| {
            if let Surface::Torus { minor, .. } = s {
                *minor = 0.0101;
            }
        }),
        ("centre moved 1e-5", |s| {
            if let Surface::Torus { frame, .. } = s {
                frame.o = frame.o + frame.z * 1e-5;
            }
        }),
    ];
    for (what, edit) in edits {
        let mut b = base.clone();
        edit(&mut b.faces[f.idx()].surface);
        clear_pcurves(&mut b, f);
        assert!(!problems(&b).is_empty(), "{what}: not reported");
        b.transform(&ck_core::xform::Xform::translation(ck_geom::Vec3::new(1e5, -2e5, 5e4)));
        assert!(!problems(&b).is_empty(), "{what}, moved far: not reported");
    }
}

/// A tube revolved from a rectangle starting 1e-5 off its axis (a bore of radius 1e-5, 20 000 long), turned and moved to
/// (1e5, -2e5, 5e4): the bore, narrower than the chord, meshed at its own width collapses in the f32 mesh that far out
/// (an f32 coordinate there is good to 0.016), which the open-edge check took for a hole. It keeps the display mesh, with a
/// note, and the exact body stays valid.
#[test]
fn bore_of_1e_5_far_from_the_origin_stays_valid() {
    let json = r#"{"format":"ck-part","version":1,"name":"tube","features":[{"id": "F1", "mode": "frame", "name": "Plane", "origin": [0, 0, 0], "type": "plane", "visible": false, "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"constraints": [], "entities": [{"id": "e1", "p1": "p1", "p2": "p2", "type": "line"}, {"id": "e2", "p1": "p2", "p2": "p3", "type": "line"}, {"id": "e3", "p1": "p3", "p2": "p4", "type": "line"}, {"id": "e4", "p1": "p4", "p2": "p1", "type": "line"}, {"construction": true, "id": "ax", "p1": "a1", "p2": "a2", "type": "line"}], "id": "F2", "name": "A", "plane": {"id": "F1", "kind": "feature"}, "points": [{"id": "p1", "x": 1e-05, "y": 0}, {"id": "p2", "x": 15000.00001, "y": 0}, {"id": "p3", "x": 15000.00001, "y": 20000}, {"id": "p4", "x": 1e-05, "y": 20000}, {"id": "a1", "x": 0, "y": -100010.00002400001}, {"id": "a2", "x": 0, "y": 100010.00002400001}], "type": "sketch"}, {"angle": 360, "axis": "ax", "body": "A", "end": "blind", "id": "F3", "name": "A", "op": "newBody", "sketch": "F2", "type": "revolve"}, {"id": "F4", "name": "Move", "rotate": {"angle": 88.62476924798143, "axis": [0.7682212795973759, 0.3841106397986879, 0.5121475197315839], "origin": [0, 0, 0]}, "translate": [100000, -200000, 50000], "type": "moveBody"}],"seq":5,"rollback":null,"material":"steel","counters":{}}"#;
    let b = build(json).unwrap();
    let p = problems(&b);
    assert!(p.is_empty(), "{p:?}");
}
