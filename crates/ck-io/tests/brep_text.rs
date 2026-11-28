//! OCCT BRep text reader: tiny shapes read back with the right faces, mass properties and numbering.
//! Fixtures are small shapes saved by FreeCAD from our own scripts (box, cylinder, sphere) and one written by hand
//! (a rational B-spline patch without pcurves, a quarter of a cylinder).
use ck_io::brep_text::read_brep;
use ck_topo::mass::mass_props;

fn fixture(name: &str) -> String {
    std::fs::read_to_string(format!("{}/tests/fixtures/brep/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * a.abs().max(b.abs()).max(1.0)
}

#[test]
fn a_box_has_six_planar_faces_and_the_oracle_volume() {
    let r = read_brep(&fixture("box_20x30x10.brp")).unwrap();
    let imp = &r.imported;
    assert_eq!((imp.solids, imp.parts.len()), (1, 1));
    assert!(imp.parts[0].refused.is_empty(), "{:?}", imp.parts[0].refused);
    assert_eq!(imp.parts[0].faces.len(), 6);
    assert!(!imp.parts[0].surface_model);
    let mut body = imp.body.clone();
    ck_topo::region::rebuild_lumps(&mut body);
    let m = mass_props(&body);
    assert!(close(m.volume, 6000.0, 1e-9), "volume {}", m.volume);
    assert!(close(m.area, 2200.0, 1e-9), "area {}", m.area);
    for (got, want) in [m.com.x, m.com.y, m.com.z].into_iter().zip([10.0, 15.0, 5.0]) {
        assert!(close(got, want, 1e-9), "com {got} vs {want}");
    }
    assert!(ck_check::validate(&body, 1e-6).is_empty(), "{:?}", ck_check::validate(&body, 1e-6));
    // numbering: faces 1..=6 and 12 edges, every face named I1.F<n>
    assert_eq!(r.faces.iter().map(|f| f.index).collect::<Vec<_>>(), vec![1, 2, 3, 4, 5, 6]);
    assert_eq!(r.faces[0].name, "I1.F1");
    assert_eq!(r.edges.len(), 12);
    assert!(r.edges.iter().all(|e| e.faces.len() == 2 && !e.degenerate), "{:?}", r.edges);
}

#[test]
fn a_cylinder_has_a_seam_and_the_oracle_volume() {
    let r = read_brep(&fixture("cylinder_r8_h10.brp")).unwrap();
    let imp = &r.imported;
    assert!(imp.parts[0].refused.is_empty(), "{:?}", imp.parts[0].refused);
    assert_eq!(imp.parts[0].faces.len(), 3);
    let mut body = imp.body.clone();
    ck_topo::region::rebuild_lumps(&mut body);
    let m = mass_props(&body);
    assert!(close(m.volume, 2010.6192982974671, 1e-9), "volume {}", m.volume);
    assert!(close(m.area, 904.7786842338603, 1e-9), "area {}", m.area);
    assert!(close(m.com.z, 5.0, 1e-9), "com z {}", m.com.z);
    assert!(ck_check::validate(&body, 1e-6).is_empty(), "{:?}", ck_check::validate(&body, 1e-6));
    // three edges (two circles and the seam)
    assert_eq!(r.edges.len(), 3);
    assert_eq!(r.edges.iter().filter(|e| e.kind == "circle").count(), 2);
}

#[test]
fn a_sphere_with_degenerate_pole_edges_is_one_face() {
    let r = read_brep(&fixture("sphere_r9.brp")).unwrap();
    let imp = &r.imported;
    assert!(imp.parts[0].refused.is_empty(), "{:?}", imp.parts[0].refused);
    assert_eq!(imp.parts[0].faces.len(), 1);
    let mut body = imp.body.clone();
    ck_topo::region::rebuild_lumps(&mut body);
    let m = mass_props(&body);
    assert!(close(m.volume, 3053.6280592892795, 1e-6), "volume {}", m.volume);
    assert!(close(m.area, 1017.8760197630929, 1e-6), "area {}", m.area);
    // the file has three edges (the seam and a degenerate edge at each pole) and numbers all of them
    assert_eq!(r.edges.len(), 3);
    assert_eq!(r.edges.iter().filter(|e| e.degenerate).count(), 2);
}

#[test]
fn a_rational_bspline_patch_without_pcurves_is_a_surface_part() {
    let r = read_brep(&fixture("rational_patch.brp")).unwrap();
    let imp = &r.imported;
    assert_eq!(imp.solids, 0);
    assert_eq!(imp.parts.len(), 1);
    assert!(imp.parts[0].surface_model, "a lone face is a surface");
    assert!(imp.parts[0].refused.is_empty(), "{:?}", imp.parts[0].refused);
    assert_eq!(r.faces.len(), 1);
    assert_eq!(r.faces[0].kind, "spline");
    let b = &imp.body;
    // every coedge got a pcurve that lands on its edge
    for c in &b.coedges {
        let pc = c.pcurve.as_ref().expect("pcurve");
        let e = b.edge(c.edge);
        let f = b.face(b.loops[c.lp.idx()].face);
        for k in 0..=4 {
            let t = e.t0 + (e.t1 - e.t0) * k as f64 / 4.0;
            let uv = pc.eval(t);
            let d = f.surface.eval(uv.x, uv.y).dist(e.curve.eval(t));
            assert!(d < 1e-5, "pcurve off its edge by {d}");
        }
    }
    // a quarter of a cylinder of radius 10 and height 5
    let m = mass_props(b);
    assert!(close(m.area, std::f64::consts::FRAC_PI_2 * 10.0 * 5.0, 1e-5), "area {}", m.area);
}

#[test]
fn text_that_is_not_brep_is_refused_with_a_code() {
    let e = read_brep("ISO-10303-21;\nHEADER;").unwrap_err();
    assert_eq!(e.code, "brepParse");
    let e = read_brep("CASCADE Topology V1, (c) Matra-Datavision\nLocations 0\nCurve2ds 0\nCurves 0\nSurfaces 0\nTShapes 0\n").unwrap_err();
    assert_eq!(e.code, "noSolid");
}

#[test]
fn a_file_cut_short_never_panics() {
    let t = fixture("cylinder_r8_h10.brp");
    for cut in (0..t.len()).step_by(37) {
        let _ = read_brep(&t[..cut]);
    }
    // damaged numbers
    let t2 = t.replace("0101000", "0101x00");
    let _ = read_brep(&t2);
}
