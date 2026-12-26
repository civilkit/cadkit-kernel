//! Blends of a whole convex polytope: every edge rounded where four rounds meet or no ball fits (octahedron, rectangular
//! pyramid), and the flat-cornered chamfer. Reference values are closed forms (Steiner polynomial of the shrunk polytope;
//! the chamfered polytope as a half-space set), checked independently of the builder.
use ck_geom::Vec3;
use ck_ops::blend::build;
use ck_ops::blend::polytope::{chamfer_flat, round_all_edges};
use ck_ops::blend::vertex::polyhedron;
use ck_topo::body::{Body, FaceName};
use std::f64::consts::PI;

/// Closed polyhedron from vertices and faces (vertex index lists, any winding), faces named `P0..`.
fn solid(verts: &[[f64; 3]], faces: &[&[usize]]) -> Body {
    let c = verts.iter().fold(Vec3::ZERO, |a, v| a + Vec3::new(v[0], v[1], v[2])) / verts.len() as f64;
    let polys: Vec<(Vec<Vec3>, FaceName)> = faces
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let mut pts: Vec<Vec3> = f.iter().map(|&k| Vec3::new(verts[k][0], verts[k][1], verts[k][2])).collect();
            let n = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
            if n.dot(pts[0] - c) < 0.0 {
                pts.reverse();
            }
            (pts, FaceName::side("F1", &format!("P{i}")))
        })
        .collect();
    polyhedron(&polys)
}

fn octahedron(s: f64) -> Body {
    let v = [[s, 0., 0.], [-s, 0., 0.], [0., s, 0.], [0., -s, 0.], [0., 0., s], [0., 0., -s]];
    let mut faces: Vec<[usize; 3]> = vec![];
    for sx in [0, 1] {
        for sy in [2, 3] {
            for sz in [4, 5] {
                faces.push([sx, sy, sz]);
            }
        }
    }
    let f: Vec<&[usize]> = faces.iter().map(|f| &f[..]).collect();
    solid(&v, &f)
}

/// Every edge of the body as a pick (the two face ids and the midpoint).
fn all_edges(b: &Body) -> Vec<(String, String, Vec3)> {
    b.edge_ids()
        .map(|e| {
            let fs = b.edge_faces(e);
            (b.face_id_str(fs[0]), b.face_id_str(fs[1]), b.edge_mid(e))
        })
        .collect()
}

/// Volume of the display mesh (triangles, independent of the exact mass integrator).
fn mesh_vol(b: &Body) -> f64 {
    let t = ck_tess::mesh::tessellate_with(b, &ck_tess::curvature::Tol::new(1e-4, 0.01));
    t.mesh.positions.chunks(9).map(|c| {
        let p = |i: usize| Vec3::new(c[3 * i] as f64, c[3 * i + 1] as f64, c[3 * i + 2] as f64);
        p(0).dot(p(1).cross(p(2))) / 6.0
    }).sum()
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn area(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).area
}

#[test]
fn octahedron_all_edges_rounded_is_the_opening() {
    // |x|+|y|+|z| <= 10, every edge rounded 2: the octahedron shrunk by 2 (s' = 10 - 2 sqrt3) grown by 2.
    // Steiner: V = 4 s'^3/3 + 8 sqrt3 s'^2 + 24 sqrt2 s' acos(1/3) + 32 pi/3
    let b = octahedron(10.0);
    let edges = all_edges(&b);
    assert_eq!(edges.len(), 12);
    let out = round_all_edges(&b, &edges, 2.0, "F2", 1e-6).expect("handled").expect("built");
    assert!((mesh_vol(&out) - 1270.7657089174302).abs() < 1e-3 * 1270.77, "mesh volume {}", mesh_vol(&out));
    assert!(ck_topo::check::check(&out, 1e-6).is_empty());
    let s = 10.0 - 2.0 * 3f64.sqrt();
    let want_v = 4.0 * s.powi(3) / 3.0 + 8.0 * 3f64.sqrt() * s * s + 24.0 * 2f64.sqrt() * s * (1.0f64 / 3.0).acos() + 32.0 * PI / 3.0;
    let want_a = 4.0 * 3f64.sqrt() * s * s + 24.0 * 2f64.sqrt() * s * (1.0f64 / 3.0).acos() + 16.0 * PI;
    assert!((vol(&out) - want_v).abs() < 1e-6 * want_v, "volume {} want {want_v}", vol(&out));
    assert!((area(&out) - want_a).abs() < 1e-6 * want_a, "area {} want {want_a}", area(&out));
    // 8 planes + 12 cylinders + 6 spheres
    assert_eq!(out.face_ids().count(), 26);
    // the public entry takes it too
    let via = build::fillet(&b, &edges, 2.0, "F2", 1e-6).unwrap();
    assert!((vol(&via) - want_v).abs() < 1e-6 * want_v);
}

#[test]
fn pyramid_apex_that_no_ball_fits_splits_along_a_ridge() {
    // pyramid on (+-10, +-6, 0), apex (0, 0, 12), every edge rounded 3/2 (Steiner of the hip roof K')
    let v = [[-10., -6., 0.], [10., -6., 0.], [10., 6., 0.], [-10., 6., 0.], [0., 0., 12.]];
    let b = solid(&v, &[&[0, 1, 2, 3], &[0, 1, 4], &[1, 2, 4], &[2, 3, 4], &[3, 0, 4]]);
    let edges = all_edges(&b);
    assert_eq!(edges.len(), 8);
    let out = round_all_edges(&b, &edges, 1.5, "F2", 1e-6).expect("handled").expect("built");
    assert!(ck_topo::check::check(&out, 1e-6).is_empty());
    // the display mesh agrees with the exact integral (a sphere patch with a pole inside it would not)
    assert!((mesh_vol(&out) - 848.690_972_160_223_9).abs() < 1e-3 * 848.69, "mesh volume {}", mesh_vol(&out));
    let want_v = 848.690_972_160_223_9;
    let want_a = 527.660_726_666_457_3;
    assert!((vol(&out) - want_v).abs() < 1e-6 * want_v, "volume {} want {want_v}", vol(&out));
    assert!((area(&out) - want_a).abs() < 1e-6 * want_a, "area {} want {want_a}", area(&out));
    // 5 planes + 8 edge rounds + the ridge round + 6 spheres (4 base corners + 2 ridge ends)
    assert_eq!(out.face_ids().count(), 5 + 8 + 1 + 6);
}

#[test]
fn a_box_is_left_to_the_ordinary_rounds() {
    let v = [[0., 0., 0.], [4., 0., 0.], [4., 5., 0.], [0., 5., 0.], [0., 0., 6.], [4., 0., 6.], [4., 5., 6.], [0., 5., 6.]];
    let b = solid(&v, &[&[0, 1, 2, 3], &[4, 5, 6, 7], &[0, 1, 5, 4], &[1, 2, 6, 5], &[2, 3, 7, 6], &[3, 0, 4, 7]]);
    let edges = all_edges(&b);
    assert!(round_all_edges(&b, &edges, 1.0, "F2", 1e-6).is_none());
}

#[test]
fn octahedron_chamfered_flat() {
    // |x|+|y|+|z| <= 10, every edge chamfered sqrt6 (planes |x|+|y| <= 8 ...), corners cut flat by |x| <= 6 ...:
    // V = 4000/3 - 352 - 64 + ... = 917.3333 (case value 2752/3), A = 64 sqrt3 + 192 sqrt2 + 96
    let b = octahedron(10.0);
    let edges = all_edges(&b);
    let out = chamfer_flat(&b, &edges, 6f64.sqrt(), "F2", 1e-6).expect("handled").expect("built");
    assert!(ck_topo::check::check(&out, 1e-6).is_empty());
    assert_eq!(out.face_ids().count(), 8 + 12 + 6);
    let want_v = 917.3333333333334;
    let want_a = 64.0 * 3f64.sqrt() + 192.0 * 2f64.sqrt() + 96.0;
    assert!((vol(&out) - want_v).abs() < 1e-9 * want_v, "{} vs {want_v}", vol(&out));
    assert!((area(&out) - want_a).abs() < 1e-9 * want_a, "{} vs {want_a}", area(&out));
}

#[test]
fn cube_all_edges_flat_chamfer_matches_the_closed_form() {
    // cube of side 10, all 12 edges chamfered 2, each corner cut flat:
    // V = a^3 - 6 a d^2 + 16/3 d^3, A = 216 + 144 sqrt2 + 16 sqrt3
    let v = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.], [0., 0., 10.], [10., 0., 10.], [10., 10., 10.], [0., 10., 10.]];
    let b = solid(&v, &[&[0, 1, 2, 3], &[4, 5, 6, 7], &[0, 1, 5, 4], &[1, 2, 6, 5], &[2, 3, 7, 6], &[3, 0, 4, 7]]);
    let edges = all_edges(&b);
    let out = chamfer_flat(&b, &edges, 2.0, "F2", 1e-6).expect("handled").expect("built");
    assert!(ck_topo::check::check(&out, 1e-6).is_empty());
    assert_eq!(out.face_ids().count(), 26);
    let want_v = 1000.0 - 6.0 * 10.0 * 4.0 + 16.0 / 3.0 * 8.0;
    let want_a = 216.0 + 144.0 * 2f64.sqrt() + 16.0 * 3f64.sqrt();
    assert!((vol(&out) - want_v).abs() < 1e-9 * want_v, "{} vs {want_v}", vol(&out));
    assert!((area(&out) - want_a).abs() < 1e-9 * want_a, "{} vs {want_a}", area(&out));
}
