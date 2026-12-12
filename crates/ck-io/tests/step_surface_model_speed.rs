//! A surface model of offset B-spline faces (what a fitted, thickened sheet part exports as: OFFSET_SURFACE over a
//! large B_SPLINE_SURFACE_WITH_KNOTS, in an OPEN_SHELL of a SHELL_BASED_SURFACE_MODEL) imports in bounded time, and the
//! speed-ups that made it so return the very numbers the plain computation gives.
//!
//! An import measures each shell's signed volume whenever it rebuilds the body's lumps (`rebuild_lumps`), and the app's
//! import rebuilds them several times (healing a copy, sorting, after healing): on a part of 300-odd such faces each pass
//! was 20 to 40 s. Two costs made it so, both fixed without changing a bit of the result:
//! - the volume integrand of an offset face evaluated the offset's second partials, which need its base's third partials,
//!   though the integrand uses the point and the first partials only (`Surface::point_and_partials`);
//! - every pass integrated every face again (`signed_volume` now keeps each face's share by the face's content).
use ck_geom::curve::Curve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_io::step::{read_step, write_step, StepOpts};
use ck_topo::body::{Body, FaceId, FaceName, VertexId};
use std::time::Instant;

/// A wavy cubic sheet of `nu` x 13 control points, 600 x 60 mm.
fn wavy_sheet(nu: usize) -> BSplineSurface {
    let nv = 13;
    let ctrl: Vec<Vec3> = (0..nu * nv)
        .map(|k| {
            let (i, j) = (k / nv, k % nv);
            let (x, y) = (600.0 * i as f64 / (nu - 1) as f64, 60.0 * j as f64 / (nv - 1) as f64);
            Vec3::new(x, y, 6.0 * (x / 25.0).sin() * (y / 17.0).cos() + 0.01 * x)
        })
        .collect();
    let (ku, kv) = (ck_geom::nurbs::basis::clamped_uniform(nu, 3), ck_geom::nurbs::basis::clamped_uniform(nv, 3));
    BSplineSurface::new(3, 3, ku, kv, nu, nv, ctrl, None).unwrap()
}

/// The fitted cubic through `n + 1` points of `s` from `a` to `b` in the parameter plane, as a STEP writer leaves a
/// surface's boundary (on the surface to the fit's accuracy only).
fn fitted(s: &Surface, a: (f64, f64), b: (f64, f64), n: usize) -> Curve {
    let pts: Vec<Vec3> = (0..=n)
        .map(|k| {
            let t = k as f64 / n as f64;
            s.eval(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
        })
        .collect();
    Curve::BSpline(ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength).unwrap())
}

/// `strips` offset faces side by side across the sheet (one open shell), and a lone rectangle well away from it (a second
/// shell, so that rebuilding the lumps measures each shell's volume), written as STEP.
fn offset_surface_model(nu: usize, strips: usize) -> String {
    let off = Surface::Offset { base: Box::new(Surface::BSpline(Box::new(wavy_sheet(nu)))), dist: 4.0 };
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let us: Vec<f64> = (0..=strips).map(|k| k as f64 / strips as f64).collect();
    let corner = |b: &mut Body, u: f64, v: f64| b.add_vertex(off.eval(u, v));
    let lo: Vec<VertexId> = us.iter().map(|&u| corner(&mut b, u, 0.0)).collect();
    let hi: Vec<VertexId> = us.iter().map(|&u| corner(&mut b, u, 1.0)).collect();
    let edge = |b: &mut Body, c: Curve, v0: VertexId, v1: VertexId| {
        let (t0, t1) = match &c {
            Curve::BSpline(bs) => bs.domain(),
            _ => unreachable!(),
        };
        b.add_edge(c, t0, t1, v0, v1)
    };
    let sides: Vec<_> = (0..=strips).map(|k| edge(&mut b, fitted(&off, (us[k], 0.0), (us[k], 1.0), 24), lo[k], hi[k])).collect();
    for k in 0..strips {
        let bottom = edge(&mut b, fitted(&off, (us[k], 0.0), (us[k + 1], 0.0), 24), lo[k], lo[k + 1]);
        let top = edge(&mut b, fitted(&off, (us[k], 1.0), (us[k + 1], 1.0), 24), hi[k], hi[k + 1]);
        let f = b.add_face(shell, off.clone(), true, FaceName::other("syn", &format!("F{}", k + 1)));
        let l = b.add_loop(f);
        b.add_coedge(l, bottom, false, None);
        b.add_coedge(l, sides[k + 1], false, None);
        b.add_coedge(l, top, true, None);
        b.add_coedge(l, sides[k], true, None);
    }
    // the lone rectangle (z = 200, normal +z)
    let lump2 = b.add_lump();
    let shell2 = b.add_shell(lump2);
    let q = [Vec3::new(0.0, 0.0, 200.0), Vec3::new(50.0, 0.0, 200.0), Vec3::new(50.0, 30.0, 200.0), Vec3::new(0.0, 30.0, 200.0)];
    let vs: Vec<VertexId> = q.iter().map(|&p| b.add_vertex(p)).collect();
    let f = b.add_face(shell2, Surface::plane(Vec3::new(0.0, 0.0, 200.0), Vec3::Z), true, FaceName::other("syn", &format!("F{}", strips + 1)));
    let l = b.add_loop(f);
    for i in 0..4 {
        let (a, z) = (q[i], q[(i + 1) % 4]);
        let e = b.add_edge(Curve::line(a, (z - a).normalize()), 0.0, a.dist(z), vs[i], vs[(i + 1) % 4]);
        b.add_coedge(l, e, false, None);
    }
    write_step(&b, "synthetic offset sheet", &StepOpts::default())
}

/// The plain sum of the faces' boundary integrals, as `signed_volume` computed it before it kept them.
fn direct_signed_volume(b: &Body, faces: &[FaceId]) -> f64 {
    let r = ck_topo::mass::ref_point_of(b);
    faces.iter().map(|&f| ck_topo::mass::face_integral_poly::<1>(b, f, 1, &|p, n| [(p - r).dot(n) / 3.0])[0]).sum()
}

/// What `rebuild_lumps` leaves, as text (every field, floats exact).
fn lumps_text(b: &Body) -> String {
    format!("{:?}", b)
}

/// The synthetic part reads as its two surface parts, the second `rebuild_lumps` of it is answered from the kept face
/// volumes (far cheaper than the first, which integrates every face), and the whole read stays well inside its bound.
///
/// Measured natively (`--profile fast`) on the dev machine at load 11-12: read 0.9 s, first rebuild 1.4 s, second 0.001
/// s. Before the two fixes: read 1.1 s, first rebuild 4.8 s, second 4.7 s. Bounds: read + first rebuild under 20 s (a busy
/// build machine runs several jobs at once); the second rebuild under a quarter of the first (fails at once when every pass
/// integrates every face again); the first rebuild under 3 times the read (1.5 now, 4.4 with the offsets' third
/// partials). The ratios compare runs under the same load.
#[test]
fn offset_surface_model_reads_and_rebuilds_in_bounded_time() {
    let text = offset_surface_model(160, 12);
    assert!(text.contains("OFFSET_SURFACE") && text.contains("SHELL_BASED_SURFACE_MODEL"), "the writer no longer writes the case");
    let t = Instant::now();
    let r = read_step(&text).unwrap();
    let t_read = t.elapsed().as_secs_f64();
    assert_eq!(r.parts.len(), 2);
    assert_eq!(r.body.num_faces(), 13);
    assert!(r.parts.iter().all(|p| p.refused.is_empty() && p.surface_model));
    let (mut a, mut b) = (r.body.clone(), r.body.clone());
    let t = Instant::now();
    ck_topo::region::rebuild_lumps(&mut a);
    let t_first = t.elapsed().as_secs_f64();
    let t = Instant::now();
    ck_topo::region::rebuild_lumps(&mut b);
    let t_second = t.elapsed().as_secs_f64();
    assert_eq!(lumps_text(&a), lumps_text(&b), "the kept volumes changed the lumps");
    eprintln!("read {t_read:.3} s, first rebuild {t_first:.3} s, second {t_second:.3} s");
    assert!(t_read + t_first < 20.0, "read {t_read:.3} s + rebuild {t_first:.3} s: over the 20 s bound");
    assert!(t_second < 0.25 * t_first, "second rebuild {t_second:.4} s against the first {t_first:.4} s: the face volumes are integrated again");
    assert!(t_first < 3.0 * t_read, "first rebuild {t_first:.3} s against the read {t_read:.3} s: the offset faces' volume integrand is slow again (third partials?)");
}

/// `signed_volume` (with its kept face shares) gives, bit for bit, the plain sum of the faces' integrals, on the first call
/// and on the next, for every shell of the STEP fixtures in the repository and of the synthetic offset part.
#[test]
fn kept_face_volumes_equal_the_direct_integrals_on_step_fixtures() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests");
    let mut files: Vec<(String, String)> = vec![("synthetic offset sheet".into(), offset_surface_model(40, 4))];
    for sub in ["golden", "fixtures"] {
        let Ok(rd) = std::fs::read_dir(dir.join(sub)) else { continue };
        let mut paths: Vec<_> = rd.flatten().map(|e| e.path()).filter(|p| matches!(p.extension().and_then(|x| x.to_str()), Some("step" | "stp"))).collect();
        paths.sort();
        for p in paths {
            files.push((p.display().to_string(), std::fs::read_to_string(&p).unwrap()));
        }
    }
    assert!(files.len() > 10, "fixtures not found");
    let mut shells = 0;
    for (name, text) in &files {
        let Ok(r) = read_step(text) else { continue };
        let b = &r.body;
        for l in b.lump_ids() {
            for &s in &b.lump(l).shells {
                let faces: Vec<FaceId> = b.shell(s).faces.clone();
                let want = direct_signed_volume(b, &faces);
                for pass in 0..2 {
                    let got = ck_topo::mass::signed_volume(b, &faces);
                    assert_eq!(got.to_bits(), want.to_bits(), "{name}: shell {s:?} pass {pass}: {got} against {want}");
                }
                shells += 1;
            }
        }
    }
    assert!(shells > 10);
}
