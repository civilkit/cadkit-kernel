//! The `subd` feature (features/subd.rs, ck_geom::subd): Catmull-Clark cages converted to closed B-spline solids.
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
