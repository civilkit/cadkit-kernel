//! The exact analysis queries on surface bodies (sheets that are not part of the solid): `curvatureAt`, `continuity`
//! and the curvature map, through `reply_with_surfaces` / `curvature_map_checked`. Sheets are cut from small solids
//! (planes, sphere, cylinder, torus, a fillet, a two-arc tube, a loft) or made on a B-spline patch. Every number the
//! test accepts is compared with a closed form or with the test's own finite differences; refusals must carry a code
//! and a detail and no numbers.
use ck_core::linalg::Vec3;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use ck_topo::body::{Body, FaceId};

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

/// The solid of a part.
fn solid(features: &[&str]) -> Body {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "regen errors: {:?}", r.errors.iter().map(|e| (&e.feature, &e.error.code)).collect::<Vec<_>>());
    ex.brep.body.clone().expect("a solid")
}

/// The faces of `b` that pass `keep`, as an open sheet.
fn sheet(b: &Body, keep: impl Fn(&Body, FaceId) -> bool) -> Body {
    let faces: Vec<FaceId> = b.face_ids().filter(|&f| keep(b, f)).collect();
    assert!(!faces.is_empty());
    ck_ops::surfacing::sheet::sheet(b, &faces)
}

fn is_plane(b: &Body, f: FaceId) -> bool {
    matches!(b.face(f).surface, Surface::Plane { .. })
}

fn sk(id: &str, points: &str, entities: &str) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{points}],"entities":[{entities}],"constraints":[]}}"#)
}

const AXIS_PTS: &str = r#"{"id":"a1","x":0,"y":0},{"id":"a2","x":0,"y":10}"#;
const AXIS: &str = r#"{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}"#;

fn revolve(angle: f64) -> String {
    format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#)
}

/// 40 x 20 x 10 box with a hole of radius 2 at (5, 5), and optionally the fillet of radius 2 on one top edge.
fn box_part(hole: bool, fillet: bool) -> Body {
    let rect = sk(
        "F1",
        r#"{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}"#,
        r#"{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}"#,
    );
    let mut f = vec![rect, r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string()];
    if hole {
        f.push(sk("F3", r#"{"id":"c","x":5,"y":5}"#, r#"{"type":"circle","id":"e1","c":"c","r":2}"#));
        f.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":10}"#.to_string());
    }
    if fillet {
        f.push(r#"{"type":"fillet","id":"F5","radius":2,"edges":[{"faces":["F2.S.e1","F2.C1"],"at":[20,0,10]}]}"#.to_string());
    }
    solid(&f.iter().map(String::as_str).collect::<Vec<_>>())
}

fn sheets(b: &Body) -> Vec<(String, Body)> {
    vec![("S".to_string(), b.clone())]
}

fn probe(sh: &Body, face: &str, p: Vec3) -> Json {
    let msg = ck_json::parse(&format!(r#"{{"points":[{{"face":"{face}","p":[{},{},{}]}}]}}"#, p.x, p.y, p.z)).unwrap();
    let r = ck_ops::curvature_at::reply_with_surfaces(&Body::new(), &sheets(sh), &msg);
    r.as_arr().unwrap()[0].clone()
}

fn v3(j: &Json, k: &str) -> Vec3 {
    let a = j.get(k).and_then(Json::as_vec3).unwrap_or_else(|| panic!("{k} in {}", ck_json::to_string(j)));
    Vec3::new(a[0], a[1], a[2])
}

fn num(j: &Json, k: &str) -> f64 {
    j.get_f64(k).unwrap_or_else(|| panic!("{k} in {}", ck_json::to_string(j)))
}

/// A confirmed record: on sheet `S`, no error.
fn ok(j: &Json) -> &Json {
    assert!(j.get("error").is_none(), "refused: {}", ck_json::to_string(j));
    assert_eq!(j.get_str("body"), Some("S"));
    j
}

/// A refusal: a code, a detail, the body, and no numbers.
fn refused<'a>(j: &'a Json, codes: &[&str]) -> &'a str {
    let code = j.get_str("error").unwrap_or_else(|| panic!("expected a refusal: {}", ck_json::to_string(j)));
    assert!(codes.contains(&code), "code {code}: {}", ck_json::to_string(j));
    assert!(j.get_str("detail").map_or(false, |d| d.len() > 20), "{}", ck_json::to_string(j));
    assert!(j.get("k1").is_none() && j.get("n").is_none());
    code
}

/// A point well inside face `f` (the centroid of a display triangle, evaluated on the surface) and its id.
fn inside(sh: &Body, f: FaceId, which: usize) -> (String, Vec3) {
    let t = ck_tess::mesh::tessellate(sh);
    let wi = sh.face_ids().position(|x| x == f).unwrap();
    let fm = t.faces[wi].as_ref().expect("meshed");
    let tri = fm.tris[(which * 7919) % fm.tris.len()];
    let uv = (fm.uv[tri[0] as usize] + fm.uv[tri[1] as usize] + fm.uv[tri[2] as usize]) * (1.0 / 3.0);
    (sh.face_id_str(f), sh.face(f).surface.eval(uv.x, uv.y))
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// The test's own principal curvatures (k1 >= k2) by central differences of `eval` with a step unlike the kernel's.
fn own_fd(s: &Surface, u: f64, v: f64, flip: bool) -> (f64, f64) {
    let h = 1e-4;
    let e = |a: f64, b: f64| s.eval(u + a * h, v + b * h);
    let su = (e(1.0, 0.0) - e(-1.0, 0.0)) * (0.5 / h);
    let sv = (e(0.0, 1.0) - e(0.0, -1.0)) * (0.5 / h);
    let suu = (e(1.0, 0.0) - e(0.0, 0.0) * 2.0 + e(-1.0, 0.0)) * (1.0 / (h * h));
    let svv = (e(0.0, 1.0) - e(0.0, 0.0) * 2.0 + e(0.0, -1.0)) * (1.0 / (h * h));
    let suv = (e(1.0, 1.0) - e(1.0, -1.0) - e(-1.0, 1.0) + e(-1.0, -1.0)) * (0.25 / (h * h));
    let mut n = su.cross(sv).normalize();
    if flip {
        n = -n;
    }
    let (ee, ff, gg) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let (l, m, nn) = (-suu.dot(n), -suv.dot(n), -svv.dot(n));
    let det = ee * gg - ff * ff;
    let mean = (ee * nn - 2.0 * ff * m + gg * l) / (2.0 * det);
    let k = (l * nn - m * m) / det;
    let d = (mean * mean - k).max(0.0).sqrt();
    (mean + d, mean - d)
}

// ------------------------------------------------------------------ curvatureAt

#[test]
fn plane_sheet_and_its_trimmed_hole() {
    let b = box_part(true, false);
    let sh = sheet(&b, is_plane);
    // the face with the hole: two loops; probing over the hole lands outside the trimmed region
    let f = sh.face_ids().find(|&f| sh.face(f).loops.len() == 2).expect("face with a hole");
    let (id, p) = inside(&sh, f, 0);
    let Surface::Plane { frame } = &sh.face(f).surface else { unreachable!() };
    let r = probe(&sh, &id, p + frame.z * 3.0);
    let r = ok(&r);
    assert!(num(r, "k1") == 0.0 && num(r, "k2") == 0.0 && num(r, "gaussian") == 0.0);
    assert!(v3(r, "p").dist(p) < 1e-9);
    assert!(v3(r, "n").cross(frame.z).len() < 1e-12);
    let centre = sh
        .face_edges(f)
        .into_iter()
        .find_map(|e| match &sh.edge(e).curve {
            ck_geom::curve::Curve::Circle { frame, .. } => Some(frame.o),
            _ => None,
        })
        .expect("hole rim");
    let r = probe(&sh, &id, centre + frame.z * 3.0);
    refused(&r, &["outsideFace"]);
    // a face id no body has is still notFound
    let r = probe(&sh, "nope", p);
    assert_eq!(ck_json::to_string(&r), r#"{"error":"notFound"}"#);
}

#[test]
fn sphere_sheet_values_pole_and_outside() {
    let pts = format!(r#"{{"id":"c","x":0,"y":0}},{{"id":"s","x":0,"y":-10}},{{"id":"n","x":0,"y":10}},{AXIS_PTS}"#);
    let ents = format!(r#"{{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"}},{{"type":"line","id":"e2","p1":"n","p2":"s"}},{AXIS}"#);
    let b = solid(&[&sk("F1", &pts, &ents), &revolve(180.0)]);
    let sh = sheet(&b, |b, f| !is_plane(b, f));
    let f = sh.face_ids().next().unwrap();
    let Surface::Sphere { frame, r: rad } = sh.face(f).surface.clone() else { panic!("a sphere face") };
    assert!(close(rad, 10.0, 1e-12));
    for which in 0..4 {
        let (id, p) = inside(&sh, f, which);
        let dir = (p - frame.o).normalize();
        let r = probe(&sh, &id, frame.o + dir * 13.0);
        let r = ok(&r);
        // the outward normal of a convex sheet cut from a solid: k1 = k2 = +1/R
        assert!(close(num(r, "k1"), 0.1, 1e-9) && close(num(r, "k2"), 0.1, 1e-9), "{}", ck_json::to_string(r));
        assert!(v3(r, "n").dist(dir) < 1e-9 && v3(r, "p").dist(frame.o + dir * 10.0) < 1e-9);
        // the antipode is on the half that was not kept
        let r = probe(&sh, &id, frame.o - dir * 13.0);
        refused(&r, &["outsideFace"]);
    }
    // the pole (a vertex of the sheet): the values a hair inside, flagged singular, or a refusal; never other numbers
    let (id, _) = inside(&sh, f, 0);
    for s in [1.0, -1.0] {
        let r = probe(&sh, &id, frame.o + frame.z * (12.0 * s));
        if r.get("error").is_some() {
            refused(&r, &["singularPoint"]);
        } else {
            let r = ok(&r);
            assert_eq!(r.get_bool("singular"), Some(true));
            assert!(close(num(r, "k1"), 0.1, 1e-6) && close(num(r, "k2"), 0.1, 1e-6));
        }
    }
}

#[test]
fn cylinder_and_torus_sheets() {
    let cyl = solid(&[
        &sk("F1", r#"{"id":"c","x":5,"y":3}"#, r#"{"type":"circle","id":"e7","c":"c","r":10}"#),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#,
    ]);
    let sh = sheet(&cyl, |b, f| !is_plane(b, f));
    let f = sh.face_ids().next().unwrap();
    let Surface::Cylinder { frame, .. } = sh.face(f).surface.clone() else { panic!("cylinder") };
    for which in 0..4 {
        let (id, p) = inside(&sh, f, which);
        let q = p - frame.o;
        let radial = (q - frame.z * q.dot(frame.z)).normalize();
        let r = probe(&sh, &id, p + radial * 2.0);
        let r = ok(&r);
        assert!(close(num(r, "k1"), 0.1, 1e-9) && close(num(r, "k2"), 0.0, 1e-9), "{}", ck_json::to_string(r));
        assert!(v3(r, "d1").dot(frame.z).abs() < 1e-9 && v3(r, "d2").cross(frame.z).len() < 1e-9);
        assert!(v3(r, "n").dist(radial) < 1e-9);
    }
    let pts = format!(r#"{{"id":"c","x":20,"y":0}},{AXIS_PTS}"#);
    let ents = format!(r#"{{"type":"circle","id":"e1","c":"c","r":5}},{AXIS}"#);
    let tor = solid(&[&sk("F1", &pts, &ents), &revolve(180.0)]);
    let sh = sheet(&tor, |b, f| !is_plane(b, f));
    let f = sh.face_ids().next().unwrap();
    let Surface::Torus { frame, major, minor } = sh.face(f).surface.clone() else { panic!("a torus face") };
    for which in 0..6 {
        let (id, p) = inside(&sh, f, which);
        let q = p - frame.o;
        let rad = q - frame.z * q.dot(frame.z);
        let rho = rad.len();
        let c = frame.o + rad.normalize() * major;
        let out = (p - c).normalize();
        let r = probe(&sh, &id, p + out * 1.0);
        let r = ok(&r);
        let (ka, kb) = (1.0 / minor, ((rho - major) / minor) / rho);
        assert!(close(num(r, "k1"), ka.max(kb), 1e-9) && close(num(r, "k2"), ka.min(kb), 1e-9), "{} vs {ka} {kb}", ck_json::to_string(r));
        assert!(v3(r, "n").dist(out) < 1e-9);
    }
}

fn patch(deg_u: usize, knots_u: Vec<f64>, rows: &[[f64; 4]]) -> BSplineSurface {
    let nu = rows.len();
    let mut ctrl = vec![];
    for (i, row) in rows.iter().enumerate() {
        for (j, z) in row.iter().enumerate() {
            ctrl.push(Vec3::new(10.0 * i as f64, 10.0 * j as f64, *z));
        }
    }
    BSplineSurface::new(deg_u, 3, knots_u, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], nu, 4, ctrl, None).unwrap()
}

#[test]
fn bspline_patch_values_knot_and_collapsed_edge() {
    // a smooth bicubic bump: every probe confirmed, and the values match the test's own differences
    let s = patch(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], &[[0.0, 1.0, 2.0, 0.0], [1.0, 6.0, -3.0, 1.0], [0.0, -2.0, 5.0, 2.0], [1.0, 0.0, 1.0, 0.0]]);
    let sh = ck_ops::patch_solid::patch_sheet("P", &s, None).unwrap();
    let f = sh.face_ids().next().unwrap();
    let id = sh.face_id_str(f);
    let surf = sh.face(f).surface.clone();
    for (u, v) in [(0.3, 0.4), (0.7, 0.2), (0.5, 0.5), (0.1, 0.9)] {
        let p = surf.eval(u, v);
        let n = surf.normal(u, v);
        let r = probe(&sh, &id, p + n * 0.5);
        let r = ok(&r);
        let (k1, k2) = own_fd(&surf, u, v, !sh.face(f).sense);
        let sc = k1.abs().max(k2.abs());
        assert!(close(num(r, "k1"), k1, 1e-5 * (1.0 + sc)) && close(num(r, "k2"), k2, 1e-5 * (1.0 + sc)), "{} vs {k1} {k2}", ck_json::to_string(r));
    }
    // a quadratic in u with a simple knot at 0.5 (C1 there; flat before it, bent after it): the curvature jumps across u = 0.5, so a probe on that
    // line has no single exact value and is refused; off the line it is confirmed
    let s = patch(2, vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], &[[0.0; 4], [0.0; 4], [0.0; 4], [12.0; 4]]);
    let sh = ck_ops::patch_solid::patch_sheet("K", &s, None).unwrap();
    let f = sh.face_ids().next().unwrap();
    let id = sh.face_id_str(f);
    let surf = sh.face(f).surface.clone();
    // (the knot line itself, through the check: the projection of a probe point lands a little off it)
    let c = ck_geom::analysis::surface_curvature(&surf.derivs2(0.5, 0.5), !sh.face(f).sense);
    let e = ck_geom::curvature_check::confirm(&surf, !sh.face(f).sense, 0.5, 0.5, &c, surf.eval(0.5, 0.5)).unwrap_err();
    // refused for the jump: the principal curvatures, or already the normal (differences across the knot tilt it by ~h x the jump)
    assert!(e.contains("disagree") || e.contains("normal is"), "{e}");
    let p = surf.eval(0.75, 0.5);
    ok(&probe(&sh, &id, p + surf.normal(0.75, 0.5) * 0.25));
    // a collapsed edge (every control point of the u = 0 row the same): singular along u = 0
    let mut s = patch(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], &[[0.0; 4], [1.0, 2.0, 2.0, 1.0], [0.0, 3.0, 3.0, 0.0], [0.0; 4]]);
    for j in 0..4 {
        s.ctrl[j] = Vec3::new(0.0, 15.0, 0.0);
    }
    let sh = ck_ops::patch_solid::patch_sheet("D", &s, None).unwrap();
    let f = sh.face_ids().next().unwrap();
    let id = sh.face_id_str(f);
    let r = probe(&sh, &id, Vec3::new(-1.0, 15.0, 0.5));
    if r.get("error").is_some() {
        refused(&r, &["singularPoint", "curvatureUnconfirmed", "outsideFace", "degenerateFace"]);
    } else {
        // the projection stopped off the collapsed edge: a regular point, whose values must match the own differences
        let surf = sh.face(f).surface.clone();
        let (u, v, _) = surf.closest_point(v3(ok(&r), "p"));
        let (k1, k2) = own_fd(&surf, u, v, !sh.face(f).sense);
        let sc = k1.abs().max(k2.abs());
        assert!(close(num(&r, "k1"), k1, 1e-3 * (1.0 + sc)) && close(num(&r, "k2"), k2, 1e-3 * (1.0 + sc)), "{}", ck_json::to_string(&r));
    }
    // the check refuses the collapsed edge itself
    let surf = sh.face(f).surface.clone();
    let c = ck_geom::analysis::surface_curvature(&surf.derivs2(0.0, 0.5), !sh.face(f).sense);
    assert!(c.singular);
}

#[test]
fn lofted_sheet_curvature_confirmed() {
    let plane = |id: &str, z: f64| format!(r#"{{"type":"plane","id":"{id}","mode":"frame","origin":[0,0,{z}],"xDir":[1,0,0],"yDir":[0,1,0]}}"#);
    let sq = r#"{"type":"sketch","id":"S0","plane":{"kind":"feature","id":"P0"},"points":[{"id":"p0","x":-10,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]}"#;
    let ci = r#"{"type":"sketch","id":"S1","plane":{"kind":"feature","id":"P1"},"points":[{"id":"O","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"O","r":8}],"constraints":[]}"#;
    let b = solid(&[&plane("P0", 0.0), sq, &plane("P1", 30.0), ci, r#"{"type":"loft","id":"L","op":"add","sketches":["S0","S1"]}"#]);
    let sh = sheet(&b, |b, f| !is_plane(b, f));
    let mut n = 0;
    for f in sh.face_ids().collect::<Vec<_>>() {
        let surf = sh.face(f).surface.clone();
        for which in 0..3 {
            let (id, p) = inside(&sh, f, which);
            let (u, v, _) = surf.closest_point(p);
            let nn = surf.normal(u, v);
            let r = probe(&sh, &id, p + nn * 0.2);
            let r = ok(&r);
            let (k1, k2) = own_fd(&surf, u, v, !sh.face(f).sense);
            let sc = k1.abs().max(k2.abs());
            assert!(close(num(r, "k1"), k1, 1e-4 * (1.0 + sc)) && close(num(r, "k2"), k2, 1e-4 * (1.0 + sc)), "{} vs {k1} {k2}", ck_json::to_string(r));
            n += 1;
        }
    }
    assert!(n >= 3);
    // the curvature map of the lofted sheet: every face confirmed
    let t = ck_tess::mesh::tessellate(&sh);
    let (m, refused) = ck_tess::curvmap::curvature_map_checked(&sh, &t);
    assert!(refused.is_empty(), "{refused:?}");
    assert_eq!(m.faces.len(), sh.face_ids().count());
    // its edges: confirmed or refused with a reason, never unconfirmed numbers
    let r = ck_ops::continuity::reply_with_surfaces(&Body::new(), &sheets(&sh), &ck_json::parse(r#"{"whole":true,"required":"G1"}"#).unwrap());
    for e in r.get_arr("edges").unwrap() {
        assert_eq!(e.get_str("body"), Some("S"));
        if e.get_str("kind") == Some("refused") {
            assert!(e.get_str("detail").is_some() && e.get_arr("samples").unwrap().is_empty());
        }
    }
}

// ------------------------------------------------------------------ curvature map

#[test]
fn curvature_map_on_sheets() {
    let pts = format!(r#"{{"id":"c","x":20,"y":0}},{AXIS_PTS}"#);
    let ents = format!(r#"{{"type":"circle","id":"e1","c":"c","r":5}},{AXIS}"#);
    let tor = solid(&[&sk("F1", &pts, &ents), &revolve(180.0)]);
    let sh = sheet(&tor, |b, f| !is_plane(b, f));
    let t = ck_tess::mesh::tessellate(&sh);
    let (m, refused) = ck_tess::curvmap::curvature_map_checked(&sh, &t);
    assert!(refused.is_empty() && m.failed.is_empty(), "{refused:?}");
    let Surface::Torus { frame, major, minor } = sh.face(sh.face_ids().next().unwrap()).surface.clone() else { unreachable!() };
    let tris = m.tri_face.len();
    assert!(tris > 0 && m.k.len() == tris * 6 && m.positions.len() == tris * 9);
    for i in 0..tris * 3 {
        let p = Vec3::new(m.positions[3 * i] as f64, m.positions[3 * i + 1] as f64, m.positions[3 * i + 2] as f64);
        let q = p - frame.o;
        let rho = (q - frame.z * q.dot(frame.z)).len();
        let (ka, kb) = (1.0 / minor, ((rho - major) / minor) / rho);
        assert!(close(m.k[2 * i] as f64, ka.max(kb), 1e-5) && close(m.k[2 * i + 1] as f64, ka.min(kb), 1e-5));
    }
    // the C1 knot patch: the faces whose map cannot be confirmed are left out with a reason, never shown
    let s = patch(2, vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], &[[0.0; 4], [0.0; 4], [0.0; 4], [12.0; 4]]);
    let sh = ck_ops::patch_solid::patch_sheet("K", &s, None).unwrap();
    let t = ck_tess::mesh::tessellate(&sh);
    let (m, refused) = ck_tess::curvmap::curvature_map_checked(&sh, &t);
    assert_eq!(m.faces.len() + refused.len() + m.failed.len(), 1);
    for (_, why) in &refused {
        assert!(why.contains("not confirmed") || why.contains("singular"), "{why}");
    }
}

// ------------------------------------------------------------------ continuity

fn cont(sh: &Body, msg: &str) -> Vec<Json> {
    let r = ck_ops::continuity::reply_with_surfaces(&Body::new(), &sheets(sh), &ck_json::parse(msg).unwrap());
    r.get_arr("edges").unwrap().to_vec()
}

/// The edge between two faces of the sheet.
fn between<'a>(edges: &'a [Json], a: &str, b: &str) -> &'a Json {
    edges
        .iter()
        .find(|e| {
            let fs: Vec<&str> = e.get_arr("faces").unwrap().iter().filter_map(Json::as_str).collect();
            fs.len() == 2 && fs.contains(&a) && fs.contains(&b)
        })
        .unwrap_or_else(|| panic!("no edge {a} / {b}"))
}

/// Every measured value of a confirmed edge, checked again here from the closed forms: planes meet at `angle`, a
/// plane and a cylinder of radius r have curvatures 0 and 1/r across the edge, two equal cylinders 1/r both.
fn samples(e: &Json) -> &[Json] {
    assert_eq!(e.get_str("body"), Some("S"));
    let s = e.get_arr("samples").unwrap();
    assert!(!s.is_empty());
    for x in s {
        assert!(x.get("rate").unwrap().is_null() && x.get("g3").unwrap().is_null());
    }
    s
}

#[test]
fn kink_between_two_planes_and_free_edges() {
    let b = box_part(false, false);
    let sh = sheet(&b, |b, f| matches!(b.face_id_str(f).as_str(), "F2.C1" | "F2.S.e1"));
    let refs = r#"[{"kind":"face","id":"F2.C1"}]"#;
    // default tolerances: a 90 degree kink is a corner (sampled, not judged)
    let edges = cont(&sh, &format!(r#"{{"refs":{refs}}}"#));
    let k = between(&edges, "F2.C1", "F2.S.e1");
    assert_eq!(k.get_str("kind"), Some("corner"), "{}", ck_json::to_string(k));
    for s in samples(k) {
        assert!(close(num(s, "angle"), 90.0, 1e-6) && num(s, "gap") < 1e-6);
    }
    // the other three edges of the top have only one face: open, free, with a reason, and no numbers
    let free: Vec<&Json> = edges.iter().filter(|e| e.get_str("kind") == Some("open")).collect();
    assert_eq!(free.len(), 3);
    for e in free {
        assert_eq!(e.get_bool("free"), Some(true));
        assert!(e.get_str("detail").unwrap().contains("free boundary"));
        assert!(e.get("worst").unwrap().is_null() && e.get_arr("samples").unwrap().is_empty());
    }
    // with an angle tolerance of 1 degree the kink is judged: G0 holds, G1 fails at 90 degrees
    let g0 = cont(&sh, &format!(r#"{{"refs":{refs},"required":"G0","tol":{{"angle":1}}}}"#));
    let k = between(&g0, "F2.C1", "F2.S.e1");
    assert_eq!((k.get_str("kind"), k.get_str("status")), (Some("judged"), Some("ok")), "{}", ck_json::to_string(k));
    let g1 = cont(&sh, &format!(r#"{{"refs":{refs},"required":"G1","tol":{{"angle":1}}}}"#));
    let k = between(&g1, "F2.C1", "F2.S.e1");
    assert_eq!(k.get_str("status"), Some("fail"));
    assert_eq!(k.get("worst").unwrap().get_str("fails"), Some("G1"));
    assert!(close(k.get_arr("max").unwrap()[1].as_f64().unwrap(), 90.0, 1e-6));
    // G3 is not confirmed on surface bodies: refused with a reason, no numbers
    let g3 = cont(&sh, &format!(r#"{{"refs":{refs},"required":"G3","tol":{{"angle":1}}}}"#));
    let k = between(&g3, "F2.C1", "F2.S.e1");
    assert_eq!((k.get_str("kind"), k.get_str("error")), (Some("refused"), Some("continuityUnconfirmed")));
    assert!(k.get_arr("samples").unwrap().is_empty() && k.get("worst").unwrap().is_null());
}

#[test]
fn fillet_sheet_is_g1_not_g2() {
    let b = box_part(false, true);
    // keep the fillet and the faces it meets, drop the bottom
    let fillet = b.face_ids().find(|&f| !is_plane(&b, f)).expect("fillet face");
    let fid = b.face_id_str(fillet);
    let sh = sheet(&b, |b, f| b.face_id_str(f) != "F2.C0");
    let refs = format!(r#"[{{"kind":"face","id":"{fid}"}}]"#);
    let g1 = cont(&sh, &format!(r#"{{"refs":{refs},"required":"G1"}}"#));
    let top = between(&g1, &fid, "F2.C1");
    assert_eq!((top.get_str("kind"), top.get_str("status")), (Some("judged"), Some("ok")), "{}", ck_json::to_string(top));
    for s in samples(top) {
        assert!(num(s, "angle") < 1e-6 && num(s, "gap") < 1e-6);
        let k = s.get_arr("curvature").unwrap();
        let (a, b) = (k[0].as_f64().unwrap().abs(), k[1].as_f64().unwrap().abs());
        assert!(close(a.max(b), 0.5, 1e-6) && a.min(b) < 1e-9, "{a} {b}");
    }
    let g2 = cont(&sh, &format!(r#"{{"refs":{refs},"required":"G2"}}"#));
    let top = between(&g2, &fid, "F2.C1");
    assert_eq!(top.get_str("status"), Some("fail"));
    assert_eq!(top.get("worst").unwrap().get_str("fails"), Some("G2"));
    assert!(top.get_arr("max").unwrap()[3].is_null());
}

#[test]
fn two_arc_tube_is_g2() {
    let pts = r#"{"id":"c","x":0,"y":0},{"id":"a","x":10,"y":0},{"id":"b","x":-10,"y":0}"#;
    let ents = r#"{"type":"arc","id":"e1","c":"c","p1":"a","p2":"b"},{"type":"arc","id":"e2","c":"c","p1":"b","p2":"a"}"#;
    let b = solid(&[&sk("F1", pts, ents), r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#]);
    let sh = sheet(&b, |b, f| !is_plane(b, f));
    let ids: Vec<String> = sh.face_ids().map(|f| sh.face_id_str(f)).collect();
    assert_eq!(ids.len(), 2, "two cylindrical faces: {ids:?}");
    let edges = cont(&sh, r#"{"whole":true,"required":"G2"}"#);
    let e = between(&edges, &ids[0], &ids[1]);
    assert_eq!((e.get_str("kind"), e.get_str("status")), (Some("judged"), Some("ok")), "{}", ck_json::to_string(e));
    for s in samples(e) {
        let k = s.get_arr("curvature").unwrap();
        assert!(close(k[0].as_f64().unwrap().abs(), 0.1, 1e-6) && close(k[1].as_f64().unwrap().abs(), 0.1, 1e-6));
        assert!(num(s, "g2") < 1e-6 && num(s, "angle") < 1e-6);
    }
    // `whole` leaves the free rims out; asking for a face lists them as free
    assert!(edges.iter().all(|e| e.get_str("kind") == Some("judged")));
    let all = cont(&sh, &format!(r#"{{"refs":[{{"kind":"face","id":"{}"}}]}}"#, ids[0]));
    assert!(all.iter().any(|e| e.get_bool("free") == Some(true)));
}

#[test]
fn bspline_patch_edges_are_free() {
    let s = patch(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], &[[0.0, 1.0, 2.0, 0.0], [1.0, 6.0, -3.0, 1.0], [0.0, -2.0, 5.0, 2.0], [1.0, 0.0, 1.0, 0.0]]);
    let sh = ck_ops::patch_solid::patch_sheet("P", &s, None).unwrap();
    let id = sh.face_id_str(sh.face_ids().next().unwrap());
    let edges = cont(&sh, &format!(r#"{{"refs":[{{"kind":"face","id":"{id}"}}]}}"#));
    assert_eq!(edges.len(), 4);
    assert!(edges.iter().all(|e| e.get_bool("free") == Some(true) && e.get_str("kind") == Some("open")));
    assert!(cont(&sh, r#"{"whole":true}"#).is_empty());
}
