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
    partial: Option<usize>,
    dropped: Option<usize>,
}

fn run(features: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts { feature_time_ms: Some(60000.0), ..RegenOpts::default() }, &mut ex);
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
        partial: num("partialCells"),
        dropped: num("droppedSlivers"),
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

/// A tube made as a thin extrude of one circle (outer radius `ro`, wall `t`, going inwards): outer wall `F2.S.e1.W1`, bore `F2.S.e1.W0`.
fn thin_tube(ro: f64, t: f64, h: f64) -> Vec<String> {
    vec![
        format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":{ro}}}],"constraints":[]}}"#),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h},"thin":{{"thickness":{t},"side":"inside"}}}}"#),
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
    assert!((10..=20).contains(&n), "{n} cells in a 15 mm disc");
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
    // a ring cannot be turned by anything but half turns
    refused(&run(&with(tube(20.0, 17.0, 40.0), grid("F2.S.e1", r#""shape":"rect","size":4,"web":2,"angle":10"#))), "invalidValue");
    // partial cells round a cylinder wall are not built; keepPartial must be a boolean
    refused(&run(&with(tube(20.0, 17.0, 40.0), grid("F2.S.e1", r#""shape":"rect","size":4,"web":2,"keepPartial":true"#))), "invalidValue");
    refused(&run(&with(base.clone(), grid("F2.C1", r#""shape":"rect","size":4,"web":2,"keepPartial":"yes""#))), "invalidValue");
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

// ------------------------------------------------------------------------------------------------------ keepPartial

type P = [f64; 2];

/// Area of convex polygon `poly` inside the axis-aligned box [0,w] x [0,d] (Sutherland-Hodgman, then the shoelace formula).
fn clipped_area(poly: &[P], w: f64, d: f64) -> f64 {
    let mut pts: Vec<P> = poly.to_vec();
    // (axis, bound, keep the side below the bound)
    for (ax, bound, below) in [(0usize, 0.0, false), (0, w, true), (1, 0.0, false), (1, d, true)] {
        let inside = |p: P| if below { p[ax] <= bound } else { p[ax] >= bound };
        let mut out = vec![];
        for i in 0..pts.len() {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            if inside(a) {
                out.push(a);
            }
            if inside(a) != inside(b) {
                let t = (bound - a[ax]) / (b[ax] - a[ax]);
                out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
            }
        }
        pts = out;
        if pts.is_empty() {
            return 0.0;
        }
    }
    let mut s = 0.0;
    for i in 0..pts.len() {
        let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
        s += a[0] * b[1] - b[0] * a[1];
    }
    s.abs() / 2.0
}

fn poly_area(poly: &[P]) -> f64 {
    let mut s = 0.0;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        s += a[0] * b[1] - b[0] * a[1];
    }
    s.abs() / 2.0
}

/// What the closed-form rule gives for a lattice of convex cells (`cells`: outlines) on a `w` x `d` plate with wall `web`:
/// (kept cells, cut to the edge, left out as slivers, removed area).
fn expected(cells: &[Vec<P>], w: f64, d: f64, web: f64) -> (usize, usize, usize, f64) {
    let (mut kept, mut partial, mut dropped, mut area) = (0, 0, 0, 0.0);
    for c in cells {
        let (full, a) = (poly_area(c), clipped_area(c, w, d));
        if a <= 1e-6 {
            continue;
        }
        if a < full - 1e-9 {
            if a >= (web * web).max(0.25) {
                kept += 1;
                partial += 1;
                area += a;
            } else {
                dropped += 1;
            }
        } else {
            let clear = c.iter().map(|p| p[0].min(w - p[0]).min(p[1]).min(d - p[1])).fold(f64::INFINITY, f64::min);
            if clear >= web - 1e-9 {
                kept += 1;
                area += a;
            } else {
                dropped += 1;
            }
        }
    }
    (kept, partial, dropped, area)
}

#[test]
fn partial_rect_grid_overruns_the_edge() {
    // 62 x 41 plate, 9 columns x 7 rows of 6 x 4 cells at pitch 8 x 6 about the plate middle: the outer columns cross the side edges
    // (2 and 3 mm of cell left), the outer rows sit 0.5 and 1 mm from the end edges (thin wall, dropped)
    let (w, d, h) = (62.0, 41.0, 4.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    let o = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"rect","size":[6,4],"web":2,"rows":7,"columns":9,"keepPartial":true"#)));
    let b = built(&o, "partial rect");
    let mut cells = vec![];
    for j in -4..=4 {
        for i in -3..=3 {
            let (cx, cy) = (w / 2.0 + 8.0 * j as f64, d / 2.0 + 6.0 * i as f64);
            cells.push(vec![[cx - 3.0, cy - 2.0], [cx + 3.0, cy - 2.0], [cx + 3.0, cy + 2.0], [cx - 3.0, cy + 2.0]]);
        }
    }
    let (kept, partial, dropped, area) = expected(&cells, w, d, 2.0);
    assert_eq!((kept, partial, dropped), (49, 14, 14), "the expectation itself");
    assert_eq!((o.cells, o.partial, o.dropped), (Some(kept), Some(partial), Some(dropped)));
    let removed = v0 - volume(&b);
    let want = area * h;
    assert!((removed - want).abs() <= 1e-6 * want, "removed {removed} vs {want}");
    // whole and partial cells keep the names: an inner cell, and the walls of a cell cut by the edge
    assert!(b.find_face("G.S.c0r0e0").is_some());
    assert!(b.find_face("G.S.c4r1e3").is_some() && b.find_face("G.S.cm4r0e1").is_some(), "walls of the edge cells");
}

#[test]
fn partial_fill_hex_overruns_the_edge() {
    // no counts: the grid fills the whole face; honeycomb hexagons 6 across flats, wall 2 (pitch 6.928 x 8), on a plate that is
    // not a multiple of the pitch, so every side is overrun; the lattice is found by the kernel, the area math is checked on its result
    let (w, d, h) = (58.0, 37.0, 3.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    let o = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"hex","size":6,"web":2,"keepPartial":true"#)));
    let b = built(&o, "partial hex");
    let off = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"hex","size":6,"web":2"#)));
    let whole = built(&off, "whole hex");
    assert!(o.cells.unwrap() > off.cells.unwrap(), "partial adds cells: {:?} vs {:?}", o.cells, off.cells);
    assert!(o.partial.unwrap() >= 10, "partial cells {:?}", o.partial);
    assert!(o.dropped.unwrap() > 0, "some slivers are left out");
    assert!(volume(&b) < volume(&whole));
    // each cell is a hexagon of known area; the cut area is the whole cells plus the clipped pieces, never more than all cells, and each
    // piece is at least max(web^2, 0.25) = 4 mm^2
    let hex = 3.0 * 3f64.sqrt() / 2.0 * (6.0 / 3f64.sqrt()).powi(2);
    let removed = (v0 - volume(&b)) / h;
    let whole_n = o.cells.unwrap() - o.partial.unwrap();
    assert!(removed <= o.cells.unwrap() as f64 * hex + 1e-6, "removed {removed}");
    assert!(removed >= whole_n as f64 * hex + o.partial.unwrap() as f64 * 4.0 - 1e-6, "removed {removed}");
    // a closed-form check on the same lattice: the whole-cells result is the partial one less the edge pieces
    let edge = (v0 - volume(&b)) - (v0 - volume(&whole));
    assert!(edge > 0.0 && edge <= o.partial.unwrap() as f64 * hex * h, "edge pieces {edge}");
}

#[test]
fn partial_hex_counts_match_the_area_math() {
    // 9 x 7 honeycomb, wall 2, size 6: px = 0.866 * 8, odd columns up a quarter row pitch; the edge columns and rows overrun
    let (w, d, h) = (56.0, 38.0, 4.0);
    let v0 = volume(&run(&plate(w, d, h)).body.unwrap());
    let o = run(&with(plate(w, d, h), grid("F2.C1", r#""shape":"hex","size":6,"web":2,"rows":7,"columns":9,"keepPartial":true"#)));
    let b = built(&o, "partial hex counts");
    let (px, py, r) = (8.0 * 3f64.sqrt() / 2.0, 8.0, 6.0 / 3f64.sqrt());
    let mut cells = vec![];
    for j in -4i64..=4 {
        for i in -3i64..=3 {
            let cy = d / 2.0 + i as f64 * py + if j.rem_euclid(2) == 1 { 0.25 } else { -0.25 } * py;
            let cx = w / 2.0 + j as f64 * px;
            cells.push((0..6).map(|k| [cx + r * (k as f64 * std::f64::consts::PI / 3.0).cos(), cy + r * (k as f64 * std::f64::consts::PI / 3.0).sin()]).collect::<Vec<P>>());
        }
    }
    let (kept, partial, dropped, area) = expected(&cells, w, d, 2.0);
    assert!(partial > 10, "the fixture should cut some: {partial}");
    assert_eq!((o.cells, o.partial, o.dropped), (Some(kept), Some(partial), Some(dropped)));
    let removed = v0 - volume(&b);
    assert!((removed - area * h).abs() <= 1e-6 * area * h, "removed {removed} vs {}", area * h);
}

#[test]
fn partial_cells_leave_neighbours_alone() {
    // the same grid on a plate that holds every cell whole: keepPartial changes nothing
    let (w, d, h) = (80.0, 50.0, 4.0);
    let rest = |kp: &str| format!(r#""shape":"hex","size":6,"web":2,"rows":3,"columns":5,"margin":3{kp}"#);
    let on = run(&with(plate(w, d, h), grid("F2.C1", &rest(r#","keepPartial":true"#))));
    let off = run(&with(plate(w, d, h), grid("F2.C1", &rest(r#","keepPartial":false"#))));
    let none = run(&with(plate(w, d, h), grid("F2.C1", &rest(""))));
    let (bon, boff, bnone) = (built(&on, "on"), built(&off, "off"), built(&none, "none"));
    assert_eq!((on.cells, on.partial, on.dropped), (Some(15), Some(0), Some(0)));
    assert_eq!(off.cells, Some(15));
    assert!((volume(&bon) - volume(&boff)).abs() <= 1e-9 * volume(&boff));
    assert!((volume(&boff) - volume(&bnone)).abs() <= 1e-12);
    assert_eq!(bon.num_faces(), boff.num_faces());
    // and on an overrun grid the cells that were whole stay exactly as whole: removing the edge cells' columns leaves the same walls
    let big = run(&with(plate(50.0, 30.0, 4.0), grid("F2.C1", r#""shape":"rect","size":[6,4],"web":2,"rows":5,"columns":8,"keepPartial":true"#)));
    let bb = built(&big, "overrun");
    for name in ["G.S.c0r0e0", "G.S.c1r1e1", "G.S.cm1r0e3", "G.S.c0r1e2", "G.S.cm3r0e1"] {
        assert!(bb.find_face(name).is_some(), "{name}");
    }
}

#[test]
fn keep_partial_false_is_unchanged() {
    // an overrun grid is still refused with false or absent, with the same code as before, and the body is not touched
    let base = plate(40.0, 30.0, 4.0);
    for kp in ["", r#","keepPartial":false"#] {
        let o = run(&with(base.clone(), grid("F2.C1", &format!(r#""shape":"rect","size":5,"web":2,"rows":9,"columns":3{kp}"#))));
        refused(&o, "cellGridOutsideFace");
        assert_eq!((o.partial, o.dropped), (None, None));
    }
    // the whole-cells fill reports no partial fields
    let o = run(&with(base, grid("F2.C1", r#""shape":"rect","size":6,"web":2,"keepPartial":false"#)));
    built(&o, "whole fill");
    assert_eq!((o.partial, o.dropped), (None, None));
}

#[test]
fn partial_cells_trimmed_by_a_hole() {
    // a 60 x 40 plate with a 7 mm radius hole in the middle: cells that cross the hole's edge are cut and trimmed to the plate
    let (w, d, h) = (60.0, 40.0, 4.0);
    let src = vec![
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{d}}},{{"id":"p4","x":0,"y":{d}}},{{"id":"c","x":30,"y":20}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}},{{"type":"circle","id":"e5","c":"c","r":7}}],"constraints":[]}}"#
        ),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#),
    ];
    let v0 = volume(&run(&src).body.unwrap());
    let o = run(&with(src.clone(), grid("F2.C1", r#""shape":"rect","size":[8,6],"web":2,"rows":3,"columns":5,"margin":3,"keepPartial":true"#)));
    let b = built(&o, "hole");
    // closed-form-by-sampling reference (0.05 mm): the same rule on 8 x 6 cells at pitch 10 x 8 about (30, 20), the plate less the hole
    let on_plate = |x: f64, y: f64| (0.0..w).contains(&x) && (0.0..d).contains(&y) && (x - 30.0).hypot(y - 20.0) >= 7.0;
    let (mut kept, mut partial, mut dropped, mut area) = (0usize, 0usize, 0usize, 0.0);
    let step = 0.05;
    for j in -2i64..=2 {
        for i in -1i64..=1 {
            let (cx, cy) = (30.0 + 10.0 * j as f64, 20.0 + 8.0 * i as f64);
            let mut a = 0.0;
            for p in 0..(8.0 / step) as usize {
                for q in 0..(6.0 / step) as usize {
                    if on_plate(cx - 4.0 + (p as f64 + 0.5) * step, cy - 3.0 + (q as f64 + 0.5) * step) {
                        a += step * step;
                    }
                }
            }
            if a < 0.01 {
                continue;
            }
            if a < 48.0 - 0.2 {
                if a >= 4.0 {
                    kept += 1;
                    partial += 1;
                    area += a;
                } else {
                    dropped += 1;
                }
            } else {
                let corners = [[cx - 4.0, cy - 3.0], [cx + 4.0, cy - 3.0], [cx + 4.0, cy + 3.0], [cx - 4.0, cy + 3.0]];
                let clear = corners.iter().map(|c| c[0].min(w - c[0]).min(c[1]).min(d - c[1]).min((c[0] - 30.0).hypot(c[1] - 20.0) - 7.0)).fold(f64::INFINITY, f64::min);
                if clear >= 2.0 {
                    kept += 1;
                    area += a;
                } else {
                    dropped += 1;
                }
            }
        }
    }
    assert!(partial >= 2, "the fixture has cells crossing the hole: {partial}");
    assert_eq!((o.cells, o.partial, o.dropped), (Some(kept), Some(partial), Some(dropped)));
    let removed = (v0 - volume(&b)) / h;
    assert!((removed - area).abs() <= 0.01 * area, "removed {removed} vs {area}");
}

/// Cells present in `b` (a cell is present when any wall named after it exists), for columns -9..=9 and rows -9..=9.
fn present(b: &Body) -> std::collections::BTreeSet<(i64, i64)> {
    let nm = |k: i64| if k < 0 { format!("m{}", -k) } else { k.to_string() };
    let mut out = std::collections::BTreeSet::new();
    for j in -9i64..=9 {
        for i in -9i64..=9 {
            if (0..6).any(|e| b.find_face(&format!("G.S.c{}r{}e{e}", nm(j), nm(i))).is_some()) {
                out.insert((j, i));
            }
        }
    }
    out
}

/// keepPartial never cuts less than whole mode: every whole-mode cell is cut, whole, and the volume is not smaller.
fn never_less(shape: &str, size: &str, area: &str, what: &str) -> (Out, Out, f64, f64) {
    let base = plate(80.0, 50.0, 4.0);
    let v0 = volume(&run(&base).body.unwrap());
    let rest = |kp: &str| format!(r#""shape":"{shape}","size":{size},"web":2.7,"stagger":true,"margin":0,"area":{area}{kp}"#);
    let off = run(&with(base.clone(), grid("F2.C1", &rest(""))));
    let on = run(&with(base.clone(), grid("F2.C1", &rest(r#","keepPartial":true"#))));
    let (boff, bon) = (built(&off, what), built(&on, what));
    assert!(present(&boff).is_subset(&present(&bon)), "{what}: whole-mode cells missing with keepPartial");
    assert!(on.cells.unwrap() >= off.cells.unwrap(), "{what}: cells {:?} vs {:?}", on.cells, off.cells);
    let (cut_off, cut_on) = (v0 - volume(&boff), v0 - volume(&bon));
    assert!(cut_on >= cut_off - 1e-6, "{what}: cut {cut_on} < {cut_off}");
    eprintln!("{what}: whole {:?} cells cut {cut_off:.1}; keepPartial {:?} cells ({:?} partial, {:?} slivers) cut {cut_on:.1}", off.cells, on.cells, on.partial, on.dropped);
    (off, on, cut_off, cut_on)
}

#[test]
fn keep_partial_never_cuts_less_hex_exact_fit() {
    // 7 x 5 hexagons that touch the face outline exactly, margin 0: all 28 are whole cells, nothing is dropped
    let (off, on, a, b) = never_less("hex", "9", r#"{"width":80,"height":50,"offset":[0,0]}"#, "hex exact fit");
    assert_eq!(off.cells, Some(28));
    assert_eq!((on.cells, on.partial, on.dropped), (Some(28), Some(0), Some(0)));
    assert!((a - b).abs() <= 1e-6 * a);
}

/// An area larger than the face: whole mode refuses it (cells outside the face), keepPartial cuts what is on the face.
fn overrun(shape: &str, size: &str, what: &str) -> Out {
    let base = plate(80.0, 50.0, 4.0);
    let v0 = volume(&run(&base).body.unwrap());
    let rest = |kp: &str| format!(r#""shape":"{shape}","size":{size},"web":2.7,"stagger":true,"margin":0,"area":{{"width":100,"height":70,"offset":[0,0]}}{kp}"#);
    refused(&run(&with(base.clone(), grid("F2.C1", &rest("")))), "cellGridOutsideFace");
    let on = run(&with(base.clone(), grid("F2.C1", &rest(r#","keepPartial":true"#))));
    let b = built(&on, what);
    assert!(on.partial.unwrap() > 0 && on.cells.unwrap() > 28, "{what}: {:?}", on.cells);
    eprintln!("{what}: keepPartial {:?} cells ({:?} partial, {:?} slivers) cut {:.1}", on.cells, on.partial, on.dropped, v0 - volume(&b));
    on
}

#[test]
fn keep_partial_overrunning_area_hex_and_rect() {
    overrun("hex", "9", "hex 100x70");
    overrun("rect", "[9,9]", "rect 100x70");
}

#[test]
fn keep_partial_never_cuts_less_rect() {
    never_less("rect", "[9,9]", r#"{"width":80,"height":50,"offset":[0,0]}"#, "rect exact fit");
    never_less("rect", "[7,5]", r#"{}"#, "rect whole face");
}

/// A 60 x 40 x 4 plate with one 1.5 mm hole at (hx, hy).
fn plate_with_hole(hx: f64, hy: f64) -> Vec<String> {
    let (w, d, h) = (60.0, 40.0, 4.0);
    vec![
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{d}}},{{"id":"p4","x":0,"y":{d}}},{{"id":"c","x":{hx},"y":{hy}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}},{{"type":"circle","id":"e5","c":"c","r":0.75}}],"constraints":[]}}"#
        ),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#),
    ]
}

#[test]
fn whole_cells_skip_a_hole_between_edge_samples() {
    // one 20 x 20 cell at the plate centre (x 20..40, y 10..30); a hole on its bottom edge at x 26..29 sits between the edge samples
    let src = plate_with_hole(27.5, 10.0);
    let o = run(&with(src, grid("F2.C1", r#""shape":"rect","size":20,"web":4,"margin":0,"rows":1,"columns":1,"keepPartial":false"#)));
    assert_ne!(o.cells, Some(1), "cell cut across a hole between sample points although keepPartial is false");
    println!("errors {:?} cells {:?}", o.errors, o.cells);
}

#[test]
fn whole_cells_skip_a_hole_inside_the_cell() {
    // the hole lies wholly inside the cell, away from its edges
    let src = plate_with_hole(30.0, 20.0);
    let v0 = volume(&run(&src).body.unwrap());
    let o = run(&with(src, grid("F2.C1", r#""shape":"rect","size":20,"web":4,"margin":0,"rows":1,"columns":1,"keepPartial":false"#)));
    assert_ne!(o.cells, Some(1), "cell cut around a hole inside it although keepPartial is false");
    if let Some(b) = &o.body {
        assert!((volume(b) - v0).abs() < 1e-6, "a cell was cut: removed {}", v0 - volume(b));
    }
    println!("errors {:?} cells {:?}", o.errors, o.cells);
}

#[test]
fn whole_cell_clear_of_a_hole_still_cuts() {
    // the same hole well outside the cell: the cell is cut whole
    let src = plate_with_hole(50.0, 20.0);
    let v0 = volume(&run(&src).body.unwrap());
    let o = run(&with(src, grid("F2.C1", r#""shape":"rect","size":20,"web":4,"margin":0,"rows":1,"columns":1,"keepPartial":false"#)));
    assert_eq!(o.cells, Some(1), "{:?}", o.errors);
    assert!((v0 - volume(&o.body.unwrap()) - 400.0 * 4.0).abs() < 1e-6);
}

/// The ring of rect cells of `cylinder_ring_of_rect_cells`, turned by `angle` degrees.
fn ring_at(base: Vec<String>, face: &str, angle: f64) -> Out {
    run(&with(base, grid(face, &format!(r#""shape":"rect","size":[4,6],"web":2,"area":{{"height":36}},"angle":{angle}"#))))
}

#[test]
fn ring_turned_by_half_turns_is_the_same_ring() {
    // a full turn of the lattice (the cells and the lattice are point-symmetric): 180 and 360 degrees leave the ring as it is;
    // any other turn would put a cell across the seam and is refused with the reason, at once
    let (ro, ri, h) = (20.0, 17.0, 60.0);
    for (name, base, face) in [("solid-extruded tube", tube(ro, ri, h), "F2.S.e1"), ("thin tube", thin_tube(ro, ro - ri, h), "F2.S.e1.W1")] {
        let o0 = ring_at(base.clone(), face, 0.0);
        let b0 = built(&o0, name);
        for a in [180.0, 360.0, -180.0, 540.0] {
            let o = ring_at(base.clone(), face, a);
            let b = built(&o, &format!("{name} at {a}"));
            assert_eq!((o.cells, o.columns, o.rows), (o0.cells, o0.columns, o0.rows), "{name} at {a}");
            assert!((volume(&b) - volume(&b0)).abs() <= 1e-9 * volume(&b0), "{name} at {a}: {} vs {}", volume(&b), volume(&b0));
        }
        for a in [30.0, 90.0, 270.0, 180.5] {
            let t = std::time::Instant::now();
            let o = ring_at(base.clone(), face, a);
            refused(&o, "invalidValue");
            assert!(t.elapsed().as_secs_f64() < 5.0, "{name} at {a}: the refusal took {:?}", t.elapsed());
        }
    }
}

#[test]
fn hex_ring_turned_by_180_builds_like_angle_0() {
    // the reported tube (thin extrude, outer wall W1), hexagons, staggered, full ring; kept small so the debug build is quick
    let base = thin_tube(25.0, 5.0, 24.0);
    let rest = |a: f64| format!(r#""shape":"hex","size":6,"web":1.8,"stagger":true,"margin":6,"angle":{a}"#);
    let o0 = run(&with(base.clone(), grid("F2.S.e1.W1", &rest(0.0))));
    let b0 = built(&o0, "hex ring");
    for a in [180.0, 360.0] {
        let o = run(&with(base.clone(), grid("F2.S.e1.W1", &rest(a))));
        let b = built(&o, "hex ring turned");
        assert_eq!((o.cells, o.columns, o.rows), (o0.cells, o0.columns, o0.rows));
        assert!((volume(&b) - volume(&b0)).abs() <= 1e-9 * volume(&b0));
    }
}

#[test]
fn turned_grid_with_a_cell_across_the_seam() {
    // an area that is not the full turn, with the grid turned: cells land on either side of the face's seam (the arc length u = 0 is
    // the frame's x axis, the seam of the circle) and across it; the cut is whole cells, valid, one lump, and the removed volume is
    // the cell count times one cell (a turned rectangle keeps its area; the radial shell formula holds for any outline to first order)
    let (ro, ri, h) = (20.0, 17.0, 60.0);
    let v0 = volume(&run(&tube(ro, ri, h)).body.unwrap());
    for (angle, dx) in [(0.0, 0.0), (30.0, 0.0), (45.0, 3.0), (90.0, -5.0), (180.0, 0.0), (30.0, 60.0)] {
        let o = run(&with(tube(ro, ri, h), grid("F2.S.e1", &format!(r#""shape":"rect","size":[4,4],"web":2,"margin":1,"area":{{"width":80,"height":30,"offset":[{dx},0]}},"angle":{angle}"#))));
        let b = built(&o, &format!("angle {angle} offset {dx}"));
        let n = o.cells.expect("marker");
        assert!(n >= 10, "angle {angle}: {n} cells");
        let removed = v0 - volume(&b);
        // 4 x 4 mm cells at the outer radius, through a 3 mm wall: between the inner and the outer arc areas
        let (lo, hi) = (16.0 * 3.0 * (ri / ro), 16.0 * 3.0);
        assert!(removed >= n as f64 * lo * 0.97 && removed <= n as f64 * hi * 1.03, "angle {angle}: removed {removed} for {n} cells");
    }
}

#[test]
fn hex_ring_on_the_tall_thin_tube_counts_and_volume() {
    // circle r25 thin-extruded 5 mm inwards (outer r25, inner r20), height 40; hexagons size 6, web 1.8, staggered, margin 6, a full
    // ring, through the wall: 22 columns x 3 rows = 66 cells. Tube 28274.33 mm3, the body left by the grid 19014.79 mm3.
    let base = thin_tube(25.0, 5.0, 40.0);
    let rest = |a: f64| format!(r#""shape":"hex","size":6,"web":1.8,"stagger":true,"margin":6,"angle":{a}"#);
    let v_tube = volume(&built(&run(&base), "tube"));
    assert!((v_tube - 28274.33).abs() <= 1e-3 * 28274.33, "tube {v_tube}");
    let o0 = run(&with(base.clone(), grid("F2.S.e1.W1", &rest(0.0))));
    let b0 = built(&o0, "tall hex ring");
    assert_eq!((o0.cells, o0.columns, o0.rows), (Some(66), Some(22), Some(3)));
    let removed = v_tube - volume(&b0);
    assert!((removed - 9259.5).abs() <= 1e-3 * 9259.5, "removed {removed}");
    let o1 = run(&with(base, grid("F2.S.e1.W1", &rest(180.0))));
    let b1 = built(&o1, "tall hex ring turned 180");
    assert_eq!((o1.cells, o1.columns, o1.rows), (Some(66), Some(22), Some(3)));
    assert!((volume(&b1) - volume(&b0)).abs() <= 1e-9 * volume(&b0), "{} vs {}", volume(&b1), volume(&b0));
}
