//! The `subd` feature (features/subd.rs, ck_geom::subd): Catmull-Clark cages converted to B-spline solids, or to sheets
//! (`op: "surface"`, open cages, `symmetry`).
//! The reference volume is the extrapolated volume of the limit points of a finer subdivision (an independent
//! estimate, see `ck_geom::subd::limit_volume_estimate`), not the patches themselves.
mod solids_common;
use ck_core::linalg::Vec3;
use ck_geom::subd::{cages, Cage};
use solids_common::*;
use std::time::Instant;

fn cage_json(c: &Cage) -> String {
    let pts: Vec<String> = c.v.iter().map(|p| format!("[{},{},{}]", p.x, p.y, p.z)).collect();
    let faces: Vec<String> = c.f.iter().map(|f| format!("[{}]", f.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","))).collect();
    format!(r#"{{"points":[{}],"faces":[{}]}}"#, pts.join(","), faces.join(","))
}

fn subd(id: &str, c: &Cage, extra: &str) -> String {
    format!(r#"{{"type":"subd","id":"{id}","cage":{}{extra}}}"#, cage_json(c))
}

fn estimate(c: &Cage, level: u32) -> f64 {
    let mut m = ck_geom::subd::Mesh::from_cage(c).unwrap();
    for _ in 0..level {
        m = m.subdivide();
    }
    ck_geom::subd::limit_volume_estimate(&m, 4)
}

#[test]
fn a_cube_cage_is_a_valid_closed_solid_near_the_limit_volume() {
    let c = cages::cube(20.0);
    // the volume differs from the limit estimate by about the deviation times the area (~2400 mm2 here)
    for (level, fit, tol) in [(1u32, "tangent", 3e-3), (2, "tangent", 1e-3), (1, "closest", 2e-4), (2, "closest", 2e-4), (1, "auto", 3e-3)] {
        let r = run(&subd("F1", &c, &format!(r#","level":{level},"fit":"{fit}","evRefine":0"#)));
        assert!(r.errors.is_empty(), "{:?}", r.errors);
        assert!(r.valid.is_empty(), "level {level}: {:?}", r.valid);
        assert_eq!(r.lumps, 1);
        assert_eq!(r.faces.len(), 24 * 4usize.pow(level - 1));
        assert!(r.faces.iter().all(|(n, k)| n.starts_with("F1.S") && *k == "spline"), "{:?}", &r.faces[..3]);
        let est = estimate(&c, level);
        let rel = (r.vol - est).abs() / est;
        eprintln!("cube level {level} fit {fit}: volume {:.4} limit estimate {est:.4} rel {rel:.1e}", r.vol);
        assert!(rel < tol, "{fit} {} {est}", r.vol);
    }
}

/// evRefine: each step round an extraordinary point leaves 3 exact quads and 1 approximated one per approximated face;
/// the solid stays valid (coarse faces meet the finer ones along split edges) and the volume closes in on the limit.
#[test]
fn refining_round_extraordinary_points() {
    let c = cages::cube(20.0);
    let est = estimate(&c, 1);
    let mut last = f64::INFINITY;
    for refine in 0..4u32 {
        let r = run(&subd("F1", &c, &format!(r#","fit":"closest","evRefine":{refine}"#)));
        assert!(r.errors.is_empty() && r.valid.is_empty(), "refine {refine}: {:?} {:?}", r.errors, r.valid);
        // per base quad: 3 exact per step, 1 approximated at the end
        assert_eq!(r.faces.len(), 24 * (3 * refine as usize + 1), "refine {refine}");
        let rel = (r.vol - est).abs() / est;
        eprintln!("cube level 1 evRefine {refine}: {} faces, volume {:.4} limit estimate {est:.4} rel {rel:.1e}", r.faces.len(), r.vol);
        assert!(rel < last.max(1e-7) * 1.5, "refine {refine}: {rel} after {last}");
        last = rel;
    }
}

#[test]
fn a_torus_cage_is_exact() {
    let c = cages::torus(20.0, 7.0, 8, 6);
    let r = run(&subd("F1", &c, ""));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    let est = estimate(&c, 1);
    assert!(near(r.vol, est, 1e-5), "{} {est}", r.vol);
}

#[test]
fn creases_ngons_and_a_cut() {
    let mut c = cages::prism(5, 15.0, 16.0);
    let crease: Vec<String> = (0..5).map(|i| format!("[{},{}]", 5 + i, 5 + (i + 1) % 5)).collect();
    let extra = format!(r#","level":2,"creases":[{}]"#, crease.join(","));
    let r = run(&subd("F1", &c, &extra));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    for i in 0..5u32 {
        c.sharp.push((5 + i, 5 + (i + 1) % 5, ck_geom::subd::CREASE));
    }
    let est = estimate(&c, 2);
    assert!(near(r.vol, est, 1e-3), "{} {est}", r.vol);
    // a boolean on the converted solid
    let cut = r#"{"type":"box","id":"F2","op":"cut","center":[10,0,0],"size":[10,40,40]}"#;
    let r2 = run(&format!("{},{cut}", subd("F1", &c, r#","level":2"#)));
    assert!(r2.errors.is_empty() && r2.valid.is_empty(), "{:?} {:?}", r2.errors, r2.valid);
    assert!(r2.vol < r.vol && r2.vol > 0.5 * r.vol, "{} {}", r2.vol, r.vol);
}

#[test]
fn step_export_reads_back_as_the_same_solid() {
    let c = cages::prism(5, 15.0, 16.0);
    let (body, _) = ck_model::features::subd::build_body("F1", &c, 2).unwrap();
    let v0 = ck_topo::mass::mass_props(&body).volume;
    let text = ck_io::step::write::write_step(&body, "subd", &Default::default());
    assert!(text.contains("B_SPLINE_SURFACE_WITH_KNOTS"));
    let back = ck_io::step::read::read_step(&text).unwrap();
    assert_eq!(back.solids, 1);
    assert!(ck_check::validate(&back.body, 1e-3).is_empty(), "{:?}", ck_check::validate(&back.body, 1e-3));
    assert_eq!(back.body.face_ids().count(), body.face_ids().count());
    let v1 = ck_topo::mass::mass_props(&back.body).volume;
    assert!(near(v1, v0, 1e-6), "{v1} {v0}");
}

#[test]
fn listed_as_a_feature_type_with_known_fields() {
    assert!(ck_model::regen::KNOWN_TYPES.contains(&"subd"));
    let want = ck_model::regen::EMPTY_FEATURE_ERRORS.iter().find(|(t, _)| *t == "subd").expect("listed").1;
    assert_eq!(want, "subdInvalid");
}

#[test]
fn an_inside_out_cage_gives_the_same_solid() {
    let mut c = cages::cube(20.0);
    let a = run(&subd("F1", &c, ""));
    for f in &mut c.f {
        f.reverse();
    }
    let b = run(&subd("F1", &c, ""));
    assert!(b.errors.is_empty() && b.valid.is_empty(), "{:?} {:?}", b.errors, b.valid);
    assert!(near(a.vol, b.vol, 1e-9), "{} {}", a.vol, b.vol);
}

/// bodyRules 2: a subd with op newBody is its own named lump next to a box; with op add it joins the box (one lump);
/// its faces keep the `<id>.S<n>` names after the boolean.
#[test]
fn body_naming() {
    let blob = |op: &str, body: &str, dx: f64| {
        let mut c = cages::cube(20.0);
        for p in &mut c.v {
            *p = *p + Vec3::new(dx, 0.0, 0.0);
        }
        subd("F2", &c, &format!(r#","op":"{op}"{body}"#))
    };
    let run_names = |feats: String| -> (Vec<String>, Vec<String>) {
        let src = format!(r#"{{"format":"ck-part","version":1,"bodyRules":2,"features":[{feats}]}}"#);
        let part = ck_model::Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Exec(ck_model::features::Brep::new());
        let r = ck_model::regen::regen(&part, &ck_model::regen::RegenOpts::default(), &mut ex);
        assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        let b = ex.0.body.as_ref().unwrap();
        let lumps = b.lump_ids().map(|l| b.lump(l).name.clone().unwrap_or_default()).collect();
        let faces = b.face_ids().map(|f| b.face_id_str(f)).collect();
        (lumps, faces)
    };
    let (lumps, faces) = run_names(format!("{BLOCK},{}", blob("newBody", r#","body":"Blob","evRefine":0"#, 40.0)));
    assert_eq!(lumps.len(), 2, "{lumps:?}");
    assert!(lumps.iter().any(|n| n == "Blob"), "{lumps:?}");
    assert_eq!(faces.iter().filter(|n| n.starts_with("F2.S")).count(), 24);
    // overlapping the box (limit surface x about 11.5..28.5 against the box's -20..20): united, still named faces
    let (lumps, faces) = run_names(format!("{BLOCK},{}", blob("add", "", 20.0)));
    assert_eq!(lumps.len(), 1, "{lumps:?}");
    assert!(faces.iter().any(|n| n.starts_with("F2.S")), "{faces:?}");
}

#[test]
fn bad_cages_are_refused_with_subd_invalid() {
    let mut c = cages::cube(10.0);
    c.f[0].reverse();
    let r = run(&subd("F1", &c, ""));
    assert_eq!(r.codes, ["subdInvalid"], "{:?}", r.errors);
    let mut c = cages::cube(10.0);
    c.f.pop();
    let r = run(&subd("F1", &c, ""));
    assert_eq!(r.codes, ["subdInvalid"], "{:?}", r.errors);
    let r = run(&subd("F1", &cages::cube(10.0), r#","level":9"#));
    assert_eq!(r.codes, ["subdInvalid"], "{:?}", r.errors);
    let r = run(&subd("F1", &cages::cube(10.0), r#","fit":"best""#));
    assert_eq!(r.codes, ["subdInvalid"], "{:?}", r.errors);
    let r = run(r#"{"type":"subd","id":"F1"}"#);
    assert_eq!(r.codes, ["subdInvalid"], "{:?}", r.errors);
}

/// Timings on larger cages (run with --ignored --nocapture).
#[test]
#[ignore]
fn timings() {
    for n in [13usize, 41] {
        let c = cages::grid_box(n, 60.0, |p| p * (1.0 + 0.1 * (p.x * 0.2).sin() * (p.y * 0.15).cos()) + Vec3::new(0.0, 0.0, 0.02 * p.x * p.y / 6.0));
        let t = Instant::now();
        let p = ck_geom::subd::to_leaves(&c, Default::default(), ck_model::features::subd::DEFAULT_REFINE).unwrap();
        let t_patch = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let (body, _) = ck_model::features::subd::build_body("F1", &c, 1).unwrap();
        let t_body = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let issues = ck_check::validate(&body, 1e-3);
        let t_val = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let vol = ck_topo::mass::mass_props(&body).volume;
        let t_mass = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let tess = ck_tess::mesh::tessellate(&body);
        let t_tess = t.elapsed().as_secs_f64();
        let est = estimate(&c, 1);
        eprintln!(
            "cage faces {} -> {} B-spline faces ({} exact): patches {t_patch:.2}s, body {t_body:.2}s, validate {t_val:.2}s ({} issues), mass {t_mass:.2}s, tessellate {t_tess:.2}s; maxDeviation {:.2e} mm, normal jump {:.2} deg, volume {vol:.2} vs limit estimate {est:.2} (rel {:.1e})",
            c.f.len(),
            p.leaves.len(),
            p.leaves.iter().filter(|x| x.exact).count(),
            issues.len(),
            p.max_deviation,
            p.max_normal_jump_deg,
            (vol - est).abs() / est
        );
        let _ = tess;
    }
}

// ---------------------------------------------------------------- open cages (panels) and symmetry

/// A crowned 1000 x 600 mm panel, symmetric in y (car axes: x along, y across, z up).
fn crown(x: f64, y: f64) -> f64 {
    400.0 - 40.0 * (y / 300.0).powi(2) - 25.0 * ((x - 500.0) / 500.0).powi(2)
}

struct Sheet {
    codes: Vec<String>,
    errors: Vec<String>,
    body: bool,
    sheet: Option<ck_topo::body::Body>,
    report: Option<ck_json::Json>,
}

fn run_sheet(feats: &str) -> Sheet {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = ck_model::Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(ck_model::features::Brep::new());
    let r = ck_model::regen::regen(&part, &ck_model::regen::RegenOpts::default(), &mut ex);
    Sheet {
        codes: r.errors.iter().map(|e| e.error.code.clone()).collect(),
        errors: r.errors.iter().map(|e| e.error.describe()).collect(),
        body: ex.0.body.is_some(),
        sheet: ex.0.surfs.iter().find(|(id, _)| id == "F1").map(|x| x.1.clone()),
        report: r.subd.iter().find(|x| x.0 == "F1").map(|x| x.1.clone()),
    }
}

/// Area of the limit surface: limit-point meshes after 4 and 5 more steps, extrapolated (error ~ h^2).
fn limit_area(c: &Cage) -> f64 {
    let area = |steps: u32| {
        let (p, _, t) = ck_geom::subd::limit_mesh(&ck_geom::subd::Mesh::from_cage(c).unwrap(), steps);
        t.iter().map(|t| (p[t[1] as usize] - p[t[0] as usize]).cross(p[t[2] as usize] - p[t[0] as usize]).len() / 2.0).sum::<f64>()
    };
    let (a4, a5) = (area(4), area(5));
    a5 + (a5 - a4) / 3.0
}

/// `,"corners":[..]` of a cage (`cage_json` writes points and faces only).
fn corners(c: &Cage) -> String {
    format!(r#","corners":[{}]"#, c.corners.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","))
}

fn check_sheet(s: &Sheet, faces: usize, boundary_edges: usize) -> ck_topo::body::Body {
    assert!(s.errors.is_empty(), "{:?}", s.errors);
    assert!(!s.body, "a sheet is not a solid");
    let b = s.sheet.clone().expect("the sheet in surfaces");
    assert_eq!(b.face_ids().count(), faces);
    let issues = ck_check::validate(&b, 1e-3);
    let open = issues.iter().filter(|i| i.code == "SHELL_OPEN").count();
    // the validator's Euler check is written for closed shells (V-E+F = 2 - 2g); a sheet with one boundary loop (a
    // disc) has 1, which it reports: accept exactly that
    let other: Vec<_> = issues
        .iter()
        .filter(|i| i.code != "SHELL_OPEN" && i.code != "VOLUME_NONPOSITIVE" && !(i.code == "EULER" && i.detail.starts_with("V-E+F-(L-F) = 1 ")))
        .collect();
    assert!(other.is_empty(), "{other:?}");
    assert_eq!(open, boundary_edges, "open edges = the outline");
    b
}

#[test]
fn an_open_cage_makes_a_sheet() {
    let c = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), crown);
    let want = limit_area(&c);
    for level in 1..=2u32 {
        let s = run_sheet(&subd("F1", &c, &format!(r#","op":"surface","level":{level}{}"#, corners(&c))));
        let b = check_sheet(&s, 24 * 4usize.pow(level), 20 * 2usize.pow(level));
        let area = ck_topo::mass::mass_props(&b).area;
        let rep = s.report.unwrap();
        let num = |k: &str| rep.get_f64(k).unwrap();
        eprintln!(
            "open 6 x 4 panel level {level}: {} faces, {} exact, maxDeviation {:.2e}, normalDeviation {:.2e}, jump {:.2e} deg, area {area:.6} vs limit {want:.6} (rel {:.1e})",
            num("faces"), num("exactFaces"), num("maxDeviation"), num("normalDeviation"), num("normalJumpDeg"), (area - want).abs() / want
        );
        assert_eq!(rep.get_bool("open"), Some(true));
        assert!(num("normalDeviation") <= num("maxDeviation") + 1e-15);
        assert!(num("maxDeviation") < 1e-6, "every face exact: no fitted deviation");
        assert_eq!(rep.get_str("fit"), Some("closest"));
        assert_eq!(num("exactFaces"), num("faces"), "every quad exact (boundary quads by reflected control points)");
        assert!(near(area, want, 1e-6), "{area} {want}");
    }
    // the outline corners left untagged: they are crease points and the corners round off; measured, not asserted
    let s = run_sheet(&subd("F1", &c, r#","op":"surface""#));
    let rep = s.report.unwrap();
    eprintln!(
        "open 6 x 4 panel, corners untagged, level 1: fit {}, maxDeviation {:.2e}, normalDeviation {:.2e}, jump {:.2e} deg",
        rep.get_str("fit").unwrap(), rep.get_f64("maxDeviation").unwrap(), rep.get_f64("normalDeviation").unwrap(), rep.get_f64("normalJumpDeg").unwrap()
    );
    // a solid op with an open cage: refused, pointing at op surface
    let s = run_sheet(&subd("F1", &c, ""));
    assert_eq!(s.codes, ["subdInvalid"]);
    assert!(s.errors[0].contains("op surface"), "{:?}", s.errors);
    // a closed cage with op surface: a closed sheet, no solid
    let s = run_sheet(&subd("F1", &cages::cube(20.0), r#","op":"surface""#));
    let b = s.sheet.expect("closed sheet");
    assert!(s.errors.is_empty() && !s.body, "{:?}", s.errors);
    assert!(ck_check::validate(&b, 1e-3).is_empty());
}

/// The half grid with its seam on y = 0 mirrors into the same sheet as the full grid.
#[test]
fn a_symmetric_half_cage_gives_the_full_sheet() {
    let full = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), crown);
    let mut half = cages::grid_sheet(6, 2, (0.0, 0.0), (1000.0, 300.0), crown);
    half.corners = vec![2, 20];
    let a = run_sheet(&subd("F1", &full, &format!(r#","op":"surface","level":2{}"#, corners(&full))));
    let ba = check_sheet(&a, 384, 80);
    for sym in [r#"{}"#, r#"{"plane":{"kind":"std","id":"xz"}}"#, r#"{"plane":{"kind":"std","id":"top"},"tolerance":0.01}"#, r#"{"origin":[0,0,0],"normal":[0,1,0]}"#] {
        let b = run_sheet(&subd("F1", &half, &format!(r#","op":"surface","level":2,"symmetry":{sym}{}"#, corners(&half))));
        let bb = check_sheet(&b, 384, 80);
        let rep = b.report.unwrap();
        assert_eq!(rep.get_f64("halfFaces"), Some(12.0), "{sym}");
        assert_eq!(rep.get_arr("seamPoints").unwrap().len(), 7);
        let (ma, mb) = (ck_topo::mass::mass_props(&ba), ck_topo::mass::mass_props(&bb));
        assert!(near(ma.area, mb.area, 1e-9), "{sym}: {} {}", ma.area, mb.area);
        let pts = |b: &ck_topo::body::Body| -> Vec<Vec3> { b.vertex_ids().map(|x| b.vertex(x).p).collect() };
        let (pa, pb) = (pts(&ba), pts(&bb));
        assert_eq!(pa.len(), pb.len());
        // each vertex has a twin in the other sheet (the numbering differs)
        let near = |p: &Vec3, set: &[Vec3]| set.iter().map(|q| p.dist(*q)).fold(f64::INFINITY, f64::min);
        let worst = pa.iter().map(|p| near(p, &pb)).chain(pb.iter().map(|p| near(p, &pa))).fold(0.0, f64::max);
        assert!(worst < 1e-9, "{sym}: vertices differ by {worst}");
    }
    // subdMesh mirrors the same way: the same triangle count, and every mesh point has a twin in the other mesh
    let m = |j: String| {
        let r = ck_model::features::subd::mesh_reply(&ck_json::parse(&j).unwrap()).unwrap();
        let p: Vec<f64> = r.get_arr("positions").unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
        (r.get_f64("triangles").unwrap(), p.chunks(3).map(|c| Vec3::new(c[0], c[1], c[2])).collect::<Vec<_>>())
    };
    let cj = |c: &Cage| format!(r#"{{"type":"subdMesh","cage":{},"corners":[{}],"steps":2"#, cage_json(c), c.corners.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","));
    let ((ta, pa), (tb, pb)) = (m(format!("{}}}", cj(&full))), m(format!(r#"{},"symmetry":{{}}}}"#, cj(&half))));
    assert_eq!(ta, tb);
    let near = |p: &Vec3, set: &[Vec3]| set.iter().map(|q| p.dist(*q)).fold(f64::INFINITY, f64::min);
    // positions are sent as f32: about 3e-5 mm at 400 mm
    let worst = pa.iter().map(|p| near(p, &pb)).chain(pb.iter().map(|p| near(p, &pa))).fold(0.0, f64::max);
    assert!(worst < 1e-4, "subdMesh points differ by {worst}");
}

#[test]
fn symmetry_refusals_name_the_points() {
    let half = cages::grid_sheet(3, 2, (0.0, 0.0), (300.0, 200.0), |_, _| 0.0);
    let cases = [
        (r#"{"origin":[0,150,0],"normal":[0,1,0]}"#, "crosses"),
        (r#"{"plane":{"kind":"std","id":"front"}}"#, "lies in the symmetry plane"),
        (r#"{"plane":{"kind":"feature","id":"P9"}}"#, "not found"),
        (r#"{"tolerance":-1}"#, "tolerance"),
        (r#"{"origin":[0,0,0]}"#, "both"),
    ];
    for (sym, want) in cases {
        let s = run_sheet(&subd("F1", &half, &format!(r#","op":"surface","symmetry":{sym}"#)));
        assert_eq!(s.codes, ["subdInvalid"], "{sym}");
        assert!(s.errors[0].contains(want), "{sym}: {:?}", s.errors);
    }
    let mut h = half.clone();
    h.v[4].y = 0.0;
    let s = run_sheet(&subd("F1", &h, r#","op":"surface","symmetry":{}"#));
    assert!(s.errors[0].contains("points 4 lie on the symmetry plane"), "{:?}", s.errors);
}

// ---------------------------------------------------------------- thickness in the cage

/// A crowned panel with thickness: a valid closed solid whose volume is area x t to within the curvature term, the
/// measured thickness range reported; a mirrored half gives the same solid; STEP reads it back.
#[test]
fn a_thickened_panel_is_a_valid_solid_with_its_thickness_measured() {
    let full = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), crown);
    let area = limit_area(&full);
    let mut half = cages::grid_sheet(6, 2, (0.0, 0.0), (1000.0, 300.0), crown);
    half.corners = vec![2, 20];
    let mut vols = vec![];
    for (t, side) in [(1.0, "back"), (3.0, "back"), (2.0, "front")] {
        let extra = format!(r#","level":1,"thickness":{{"t":{t},"side":"{side}"}}{}"#, corners(&full));
        let r = run(&subd("F1", &full, &extra));
        assert!(r.errors.is_empty(), "{:?}", r.errors);
        assert!(r.valid.is_empty(), "t {t} {side}: {:?}", r.valid);
        assert_eq!(r.lumps, 1);
        let s = run_sheet(&subd("F1", &full, &extra));
        let rep = s.report.unwrap();
        let (lo, hi) = (rep.get_f64("thicknessMin").unwrap(), rep.get_f64("thicknessMax").unwrap());
        let rel = r.vol / (area * t) - 1.0;
        eprintln!(
            "thickened panel t {t} {side}: {} faces, thickness {lo:.5}..{hi:.5} mm ({} samples, inner fit residual {:.1e} mm), maxDeviation {:.2e} normalDeviation {:.2e}, volume {:.1} = area x t {:+.2e}",
            r.faces.len(), rep.get_f64("thicknessSamples").unwrap(), rep.get_f64("innerFitResidual").unwrap(), rep.get_f64("maxDeviation").unwrap(), rep.get_f64("normalDeviation").unwrap(), r.vol, rel
        );
        let th = ck_geom::subd::thicken_cage(&full, t, side == "back").unwrap();
        let est = ck_geom::subd::limit_volume_estimate(&ck_geom::subd::Mesh::from_cage(&th.cage).unwrap(), 4);
        eprintln!("  limit volume estimate of the thickened cage {est:.1} (B-rep {:+.2e}); area x t {:.1}", r.vol / est.abs() - 1.0, area * t);
        assert!(lo > 0.999 * t && hi < 1.001 * t, "{lo} {hi}");
        // a 1000 x 600 panel crowned 40 mm: the offset area differs from the sheet's by about t x mean curvature
        assert!(rel.abs() < 3e-3, "{rel}");
        vols.push(r.vol);
        if side == "back" && t == 1.0 {
            let rh = run(&subd("F1", &half, &format!(r#","level":1,"symmetry":{{}},"thickness":{{"t":1}}{}"#, corners(&half))));
            assert!(rh.errors.is_empty() && rh.valid.is_empty(), "{:?} {:?}", rh.errors, rh.valid);
            assert!(near(rh.vol, r.vol, 1e-9), "{} {}", rh.vol, r.vol);
        }
    }
    // STEP round trip of the thickened cage
    let th = ck_geom::subd::thicken_cage(&full, 2.0, true).unwrap();
    let (body, _) = ck_model::features::subd::build_body("F1", &th.cage, 1).unwrap();
    let text = ck_io::step::write::write_step(&body, "panel", &Default::default());
    let back = ck_io::step::read::read_step(&text).unwrap();
    assert_eq!(back.solids, 1);
    assert!(ck_check::validate(&back.body, 1e-3).is_empty());
    // refusals
    let r = run(&subd("F1", &full, r#","op":"surface","thickness":{"t":1}"#));
    assert_eq!(r.codes, ["subdInvalid"]);
    let r = run(&subd("F1", &cages::cube(20.0), r#","thickness":{"t":1}"#));
    assert_eq!(r.codes, ["subdInvalid"]);
    let r = run(&subd("F1", &full, r#","thickness":{"t":-1}"#));
    assert_eq!(r.codes, ["subdInvalid"]);
}
