//! Timings of the `subd` conversion on box, ball, cylinder and free-form cages of about 50, 200, 1,000 and 10,000 faces.
//! usage: cargo run --profile fast -p ck-model --example subd_bench -- [kind] [faces] [level]
//!   kind: box | ball | cylinder | blob | all (default all); faces: about how many cage faces; level: 1 or 2
//! One line per case: B-rep faces, tessellated triangles, and the time of each stage; plus the direct display path
//! (the limit surface as a triangle mesh straight from subdivision, no B-rep).
use ck_core::linalg::Vec3;
use ck_geom::subd::{self, cages, Cage, Mesh, Options};
use std::time::Instant;

fn cage(kind: &str, faces: usize) -> Cage {
    let n = ((faces as f64 / 6.0).sqrt().round() as usize).max(2);
    match kind {
        "box" => cages::grid_box(n, 60.0, |p| p),
        "ball" => cages::grid_box(n, 60.0, |p| p.normalize() * 40.0),
        "blob" => cages::grid_box(n, 60.0, |p| p * (1.0 + 0.15 * (p.x * 0.2).sin() * (p.y * 0.15).cos()) + Vec3::new(0.0, 0.0, 0.02 * p.x * p.y / 6.0)),
        _ => {
            // a cylinder: `sides` round, `rings` bands, faces ~ sides * rings + 2 caps
            let sides = ((faces as f64).sqrt().round() as usize).max(4);
            let rings = (faces / sides).max(1);
            let zs: Vec<f64> = (0..=rings).map(|i| -30.0 + 60.0 * i as f64 / rings as f64).collect();
            cages::banded(sides, 25.0, &zs)
        }
    }
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let kinds: Vec<&str> = match a.first().map(|s| s.as_str()) {
        Some("all") | None => vec!["box", "ball", "cylinder", "blob"],
        Some(k) => vec![k],
    };
    let sizes: Vec<usize> = a.get(1).map(|s| s.split(",").map(|x| x.parse().unwrap()).collect()).unwrap_or(vec![50, 200, 1000, 10000]);
    let levels: Vec<u32> = a.get(2).map(|s| vec![s.parse().unwrap()]).unwrap_or(vec![1, 2]);
    for &kind in &kinds {
        for &size in &sizes {
            for &level in &levels {
                let c = cage(kind, size);
                let t = Instant::now();
                let mut m = Mesh::from_cage(&c).unwrap();
                for _ in 0..level {
                    m = m.subdivide();
                }
                let t_sub = t.elapsed().as_secs_f64();
                // the display path: two more steps, limit positions and normals, triangles
                let t = Instant::now();
                let (pos, _, tris) = subd::limit_mesh(&m, 2);
                let t_disp = t.elapsed().as_secs_f64();
                let t = Instant::now();
                let (l, fit) = ck_model::features::subd::leaves_auto(&c, level, ck_model::features::subd::DEFAULT_REFINE).unwrap();
                let t_conv = t.elapsed().as_secs_f64();
                let t = Instant::now();
                let body = ck_model::features::subd::body_from("F1", &l).unwrap();
                let t_body = t.elapsed().as_secs_f64();
                let t = Instant::now();
                let issues = ck_check::validate(&body, 1e-3).len();
                let t_val = t.elapsed().as_secs_f64();
                let t = Instant::now();
                let tess = ck_tess::mesh::tessellate(&body);
                let t_tess = t.elapsed().as_secs_f64();
                let _ = Options::default();
                println!(
                    "{kind:8} cage {:6} faces level {level}: {:7} B-rep faces ({:7} exact, fit {fit}), {:8} triangles | subdivide {:.3}s convert {:.3}s B-rep {:.3}s validate {:.3}s ({issues} issues) tessellate {:.3}s | max deviation {:.2e} mm, normal jump {:.2} deg | display mesh: {} triangles, {} points in {:.3}s",
                    c.f.len(),
                    l.leaves.len(),
                    l.leaves.iter().filter(|x| x.exact).count(),
                    tess.mesh.tri_face.len(),
                    t_sub,
                    t_conv,
                    t_body,
                    t_val,
                    t_tess,
                    l.max_deviation,
                    l.max_normal_jump_deg,
                    tris.len(),
                    pos.len(),
                    t_disp
                );
            }
        }
    }
}
