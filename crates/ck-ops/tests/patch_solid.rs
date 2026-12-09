//! A surface patch from a control net closed into a block (ck-ops patch_solid). Closed forms: the bicubic Bezier dome
//! over a square has volume 400 * sum(z_ij) / 16 (x = 20u, y = 20v, each cubic Bernstein integrates to 1/4).
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;
use ck_ops::patch_solid::{patch_sheet, patch_solid, PatchClose};

const Z: [[f64; 4]; 4] = [[4., 6., 7., 5.], [6., 14., 12., 7.], [5., 13., 16., 8.], [3., 6., 8., 6.]];

fn dome() -> BSplineSurface {
    let mut c = vec![];
    for i in 0..4 {
        for j in 0..4 {
            c.push(Vec3::new(20.0 * i as f64 / 3.0, 20.0 * j as f64 / 3.0, Z[i][j]));
        }
    }
    let k = vec![0., 0., 0., 0., 1., 1., 1., 1.];
    BSplineSurface::new(3, 3, k.clone(), k, 4, 4, c, None).unwrap()
}

fn floor(z: f64) -> PatchClose {
    PatchClose { dir: Vec3::new(0., 0., -1.), plane_o: Vec3::new(0., 0., z), plane_n: Vec3::new(0., 0., 1.) }
}

#[test]
fn bezier_dome_block_volume_is_the_closed_form() {
    let b = patch_solid("F1", &dome(), None, &floor(0.0)).unwrap();
    let issues = ck_check::validate(&b, 1e-6);
    assert!(issues.is_empty(), "{issues:?}");
    let m = ck_topo::mass::mass_props(&b);
    let sum: f64 = Z.iter().flatten().sum();
    let want = 400.0 * sum / 16.0;
    assert!((m.volume - want).abs() < 1e-6 * want, "{} vs {}", m.volume, want);
    assert_eq!(b.num_faces(), 6);
}

#[test]
fn the_raised_floor_and_a_flipped_net_give_the_same_orientation() {
    // floor at z = -5: the volume gains 400 * 5
    let b = patch_solid("F1", &dome(), None, &floor(-5.0)).unwrap();
    let want = 400.0 * Z.iter().flatten().sum::<f64>() / 16.0 + 2000.0;
    let m = ck_topo::mass::mass_props(&b);
    assert!((m.volume - want).abs() < 1e-6 * want, "{} vs {}", m.volume, want);
    // the same patch with u and v swapped (normal flips): same solid
    let t = dome().transposed();
    let b2 = patch_solid("F1", &t, None, &floor(0.0)).unwrap();
    assert!(ck_check::validate(&b2, 1e-6).is_empty());
    let want = 400.0 * Z.iter().flatten().sum::<f64>() / 16.0;
    assert!((ck_topo::mass::mass_props(&b2).volume - want).abs() < 1e-6 * want);
}

#[test]
fn a_floor_inside_the_patch_is_refused() {
    let e = patch_solid("F1", &dome(), None, &floor(10.0)).unwrap_err();
    assert!(e.starts_with("patchCrossesPlane"), "{e}");
    let e = patch_solid("F1", &dome(), None, &PatchClose { dir: Vec3::new(1., 0., 0.), ..floor(0.0) }).unwrap_err();
    assert!(e.starts_with("patchPlaneParallel"), "{e}");
}

#[test]
fn a_sheet_is_one_face() {
    let b = patch_sheet("F1", &dome(), None).unwrap();
    assert_eq!(b.num_faces(), 1);
}
