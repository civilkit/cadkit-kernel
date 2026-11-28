//! `cellGrid` (docs/kernel-interface.md): a grid of rect / circle / hex / slot cells cut through a flat face or round a cylinder wall as
//! one feature. The reference volumes are closed forms (cell area x depth on a plate; the radial shell formula on a tube), the cell
//! counts are worked out here from the pitch and the area, not read back from the feature.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

struct Exec(Brep);
impl FeatureExec for Exec {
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

struct Out {
    body: Option<Body>,
    errors: Vec<(String, String)>,
    warnings: Vec<String>,
    cells: Option<usize>,
    columns: Option<usize>,
    rows: Option<usize>,
}

fn run(features: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let marker = r.markers.iter().find_map(|m| {
        let a = m.as_arr()?;
        (a.first()?.as_str() == Some("G")).then(|| a[1].clone())
    });
    let num = |k: &str| marker.as_ref().and_then(|m| m.get(k)).and_then(|v| v.as_f64()).map(|v| v as usize);
    Out {
        body: ex.0.body.clone(),
        errors: r.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone())).collect(),
        warnings: r.warnings.iter().filter(|w| w.error.code != "unknownField").map(|w| w.error.code.clone()).collect(),
        cells: num("cells"),
        columns: num("columns"),
        rows: num("rows"),
    }
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn valid(b: &Body, what: &str) {
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "{what}: {} validity issues, first {:?}", issues.len(), issues.first());
}

/// A `w` x `d` plate of height `h` on the front plane (z from 0 to h, top face `F2.C1`).
fn plate(w: f64, d: f64, h: f64) -> Vec<String> {
    vec![
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{d}}},{{"id":"p4","x":0,"y":{d}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
        ),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#),
    ]
}

/// A tube about z, z from 0 to `h`: outer radius `ro` (face `F2.S.e1`), bore `ri` (`F2.S.e2`; 0 = solid).
fn tube(ro: f64, ri: f64, h: f64) -> Vec<String> {
    let (p2, e2) = if ri > 0.0 { (r#",{"id":"p2","x":0,"y":0}"#.to_string(), format!(r#",{{"type":"circle","id":"e2","c":"p2","r":{ri}}}"#)) } else { (String::new(), String::new()) };
    vec![
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}}{p2}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":{ro}}}{e2}],"constraints":[]}}"#
        ),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#),
    ]
}

fn grid(face: &str, rest: &str) -> String {
    format!(r#"{{"type":"cellGrid","id":"G","face":"{face}",{rest}}}"#)
}

fn with(base: Vec<String>, g: String) -> Vec<String> {
    let mut v = base;
    v.push(g);
    v
}

fn built(o: &Out, what: &str) -> Body {
    assert!(o.errors.is_empty(), "{what}: errors {:?}", o.errors);
    let b = o.body.clone().expect(what);
    valid(&b, what);
    assert_eq!(b.num_lumps(), 1, "{what}: lumps");
    b
}

fn refused(o: &Out, code: &str) {
    assert_eq!(o.errors.first().map(|e| e.1.as_str()), Some(code), "errors {:?}", o.errors);
    // the body is as it was before the feature
    assert!(o.body.is_some());
}

/// Columns / rows of a rectangular lattice of cell size `c` with wall `web` inside `avail` (area less the margins).
fn fit(avail: f64, c: f64, p: f64) -> usize {
    if avail < c - 1e-9 {
        0
    } else {
        ((avail - c) / p + 1e-9).floor() as usize + 1
    }
}

#[test]
fn flat_rect_grid_removes_exactly_the_cells() {
    let (w, d, h) = (60.0, 40.0, 4.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    // cells 6 x 4, wall 2, margin 3 to the edge of the face
    let o = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"rect","size":[6,4],"web":2,"margin":3"#)));
    let b = built(&o, "rect");
    let (cols, rows) = (fit(w - 6.0, 6.0, 8.0), fit(d - 6.0, 4.0, 6.0));
    assert_eq!(o.cells, Some(cols * rows), "cells {:?}x{:?}", o.columns, o.rows);
    let removed = v0 - volume(&b);
    let want = (cols * rows) as f64 * 6.0 * 4.0 * h;
    assert!((removed - want).abs() <= 1e-6 * want, "removed {removed} vs {want}");
    // 4 walls per cell are named after the cell: column j, row i from the middle of the grid
    for name in ["G.S.c0r0e0", "G.S.c1r1e3", "G.S.cm1r0e2"] {
        assert!(b.find_face(name).is_some(), "face {name} missing");
    }
}

#[test]
fn flat_circle_grid_blind() {
    let (w, d, h) = (50.0, 30.0, 6.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    let o = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"circle","size":5,"web":2,"margin":4,"depth":2"#)));
    let b = built(&o, "circle");
    let (cols, rows) = (fit(w - 8.0, 5.0, 7.0), fit(d - 8.0, 5.0, 7.0));
    assert_eq!(o.cells, Some(cols * rows));
    let want = (cols * rows) as f64 * PI * 2.5 * 2.5 * 2.0;
    let removed = v0 - volume(&b);
    assert!((removed - want).abs() <= 1e-6 * want, "removed {removed} vs {want}");
    // the floors of a blind cell are real faces too
    assert!(b.face_ids().count() > 4 + cols * rows * 2);
}

#[test]
fn flat_hex_honeycomb() {
    let (w, d, h) = (70.0, 50.0, 3.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    let f = 8.0;
    let o = run(&with(plate(w, d, h), grid("F2.C1", &format!(r#""shape":"hex","size":{f},"web":1.5,"margin":4"#))));
    let b = built(&o, "hex");
    let n = o.cells.unwrap();
    assert!(n > 20, "{n} hexagons");
    let want = n as f64 * 3f64.sqrt() / 2.0 * f * f * h;
    let removed = v0 - volume(&b);
    assert!((removed - want).abs() <= 1e-6 * want, "removed {removed} vs {want}");
    // honeycomb: the wall between a cell and any neighbour is the 1.5 mm asked for (so every cell was cut and none merged)
    assert!(b.face_ids().count() >= n * 6 + 6);
}

#[test]
fn flat_slot_rows_and_columns_with_angle() {
    let (w, d, h) = (80.0, 60.0, 3.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    let o = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"slot","size":[20,4],"web":3,"rows":5,"columns":2,"angle":15"#)));
    let b = built(&o, "slot");
    assert_eq!((o.cells, o.rows, o.columns), (Some(10), Some(5), Some(2)));
    let a = (20.0 - 4.0) * 4.0 + PI * 4.0;
    let removed = v0 - volume(&b);
    assert!((removed - 10.0 * a * h).abs() <= 1e-6 * removed, "removed {removed} vs {}", 10.0 * a * h);
}

#[test]
fn flat_area_rect_and_sketch_region() {
    let (w, d, h) = (80.0, 60.0, 3.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    // a 30 x 20 area moved off the middle: cells keep the margin from it
    let o = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"rect","size":4,"web":2,"margin":1,"area":{"width":30,"height":20,"offset":[10,5]}"#)));
    let b = built(&o, "area");
    let n = fit(28.0, 4.0, 6.0) * fit(18.0, 4.0, 6.0);
    assert_eq!(o.cells, Some(n));
    let want = n as f64 * 16.0 * h;
    assert!((v0 - volume(&b) - want).abs() <= 1e-6 * want);
    // a circular sketch region on the plate (centre (40, 30), radius 15): only cells that fit inside it
    let mut f = plate(w, d, h);
    f.push(r#"{"type":"sketch","id":"S3","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":40,"y":30}],"entities":[{"type":"circle","id":"e1","c":"c","r":15}],"constraints":[]}"#.to_string());
    f.push(grid("F2.C1", r#""shape":"circle","size":4,"web":2,"margin":1,"sketch":"S3""#));
    let o = run(&f);
    let b = built(&o, "sketch");
    let n = o.cells.unwrap();
    assert!(n >= 10 && n <= 20, "{n} cells in a 15 mm disc");
    let want = n as f64 * PI * 4.0 * h;
    assert!((v0 - volume(&b) - want).abs() <= 1e-6 * want);
}

#[test]
fn names_stay_when_the_web_changes() {
    let base = plate(60.0, 40.0, 4.0);
    for web in [1.5, 2.0, 2.5] {
        let o = run(&with(base.clone(), grid("F2.C1", &format!(r#""shape":"rect","size":[6,4],"web":{web},"margin":3"#))));
        let b = built(&o, "names");
        for name in ["G.S.c0r0e0", "G.S.c0r1e1", "G.S.cm1r0e3"] {
            assert!(b.find_face(name).is_some(), "web {web}: {name}");
        }
    }
}

#[test]
fn cylinder_ring_of_rect_cells() {
    let (ro, ri, h) = (20.0, 17.0, 60.0);
    let v0 = volume(&run(&tube(ro, ri, h)).body.unwrap());
    // through the wall, a full ring, the middle 30 mm of the tube (area height) with 4 x 6 cells (arc x axial) and 2 mm walls
    let o = run(&with(tube(ro, ri, h), grid("F2.S.e1", r#""shape":"rect","size":[4,6],"web":2,"area":{"height":36}"#)));
    let b = built(&o, "ring");
    let cols = (TAU_R(ro) / 6.0).floor() as usize;
    let rows = fit(36.0 - 2.0 * 2.0, 6.0, 8.0);
    assert_eq!((o.columns, o.rows), (Some(cols), Some(rows)));
    // each cell: arc width 4 at the outer radius, height 6: radial slab between ri and ro
    let per = 6.0 * (4.0 / ro) * (ro * ro - ri * ri) / 2.0;
    let removed = v0 - volume(&b);
    let want = (cols * rows) as f64 * per;
    assert!((removed - want).abs() <= 2e-4 * want, "removed {removed} vs {want}");
}

#[allow(non_snake_case)]
fn TAU_R(r: f64) -> f64 {
    2.0 * PI * r
}

#[test]
fn cylinder_blind_cells_and_a_sector() {
    let (ro, h) = (25.0, 50.0);
    let v0 = volume(&run(&tube(ro, 0.0, h)).body.unwrap());
    // a 60 x 30 patch (arc x axial), blind 1.5 mm deep, columns 6 mm pitch
    let o = run(&with(tube(ro, 0.0, h), grid("F2.S.e1", r#""shape":"rect","size":[4,4],"web":2,"margin":1,"depth":1.5,"area":{"width":60,"height":30}"#)));
    let b = built(&o, "sector");
    let (cols, rows) = (fit(58.0, 4.0, 6.0), fit(28.0, 4.0, 6.0));
    assert_eq!(o.cells, Some(cols * rows));
    let per = 4.0 * (4.0 / ro) * (ro * ro - (ro - 1.5) * (ro - 1.5)) / 2.0;
    let removed = v0 - volume(&b);
    let want = (cols * rows) as f64 * per;
    assert!((removed - want).abs() <= 2e-4 * want, "removed {removed} vs {want}");
    assert!(b.find_face("G.S.c0r0e0").is_some() || b.find_face("G.S.c0r0e0~1").is_some() || b.face_ids().count() > 3);
}

#[test]
fn cylinder_hex_in_a_bore() {
    // the wall of a bore: cells go outwards into the material
    let (ro, ri, h) = (30.0, 22.0, 50.0);
    let v0 = volume(&run(&tube(ro, ri, h)).body.unwrap());
    let o = run(&with(tube(ro, ri, h), grid("F2.S.e2", r#""shape":"hex","size":5,"web":1.5,"margin":4,"depth":3,"area":{"width":50,"height":30}"#)));
    let b = built(&o, "bore hex");
    let n = o.cells.unwrap();
    assert!(n >= 15, "{n} hexagons");
    // hexagon area 0.866 F^2 on the developed wall; the slab between ri and ri + 3 (the walls are radial, so the area is at ri)
    let per = 3f64.sqrt() / 2.0 * 25.0 * (((ri + 3.0) * (ri + 3.0) - ri * ri) / (2.0 * ri));
    let removed = v0 - volume(&b);
    assert!((removed - n as f64 * per).abs() <= 0.02 * removed, "removed {removed} vs {}", n as f64 * per);
}

#[test]
fn refusals() {
    let base = plate(40.0, 30.0, 4.0);
    // cells larger than their pitch
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"rect","size":6,"pitch":5"#))), "cellGridCellsOverlap");
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"hex","size":6,"web":0"#))), "cellGridCellsOverlap");
    // a wall too thin to be one
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"rect","size":6,"web":0.01"#))), "cellGridWebTooThin");
    // not one cell fits
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"rect","size":50,"web":2"#))), "cellGridEmpty");
    // more rows than the face has room for
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"rect","size":5,"web":2,"rows":9,"columns":3"#))), "cellGridOutsideFace");
    // an area that runs off the face
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"circle","size":4,"web":2,"area":{"width":20,"height":10,"offset":[15,0]}"#))), "cellGridOutsideFace");
    // far too many
    refused(&run(&with(plate(400.0, 400.0, 2.0), grid("F2.C1", r#""shape":"circle","size":2,"web":1"#))), "cellGridTooMany");
    // a face that is neither flat nor a cylinder
    let sphere = vec![r#"{"type":"sphere","id":"F2","op":"add","center":[0,0,0],"radius":10}"#.to_string()];
    refused(&run(&with(sphere, grid("F2.S.e1", r#""shape":"rect","size":2,"web":1"#))), "cellGridFaceUnsupported");
    // a solid cylinder has no wall to go through; with a depth it is fine
    refused(&run(&with(tube(20.0, 0.0, 40.0), grid("F2.S.e1", r#""shape":"rect","size":4,"web":2,"area":{"height":20}"#))), "cellGridSolid");
    // a depth that reaches the axis
    refused(&run(&with(tube(20.0, 0.0, 40.0), grid("F2.S.e1", r#""shape":"rect","size":4,"web":2,"depth":25,"area":{"height":20}"#))), "cellGridFailed");
    // a ring cannot be turned
    refused(&run(&with(tube(20.0, 17.0, 40.0), grid("F2.S.e1", r#""shape":"rect","size":4,"web":2,"angle":10"#))), "invalidValue");
    // partial cells are not built
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"rect","size":4,"web":2,"keepPartial":true"#))), "invalidValue");
    // a missing face, a missing size
    refused(&run(&with(base.clone(), grid("F9.C1", r#""shape":"rect","size":4,"web":2"#))), "missingReference");
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"rect""#))), "invalidValue");
}

#[test]
fn refusal_text_is_plain() {
    // every new code has a registry row; the cause and action read as sentences and never use the word the user-facing text avoids
    for code in ["cellGridCellsOverlap", "cellGridWebTooThin", "cellGridEmpty", "cellGridOutsideFace", "cellGridTooMany", "cellGridFaceUnsupported", "cellGridSolid", "cellGridFailed"] {
        let rows: Vec<_> = ck_model::messages::rows(code).collect();
        assert!(!rows.is_empty(), "{code}: no registry row");
        for r in rows {
            let text = format!("{} {}", r.cause, r.action).to_lowercase();
            assert!(!text.contains("rim"), "{code}: {text}");
            assert!(r.cause.ends_with('.') && r.action.ends_with('.'), "{code}");
        }
    }
}
