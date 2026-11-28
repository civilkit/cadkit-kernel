//! A revolve of regions on both sides of the axis: the far regions turn about the reversed axis, so they sweep the same ring as
//! the near ones. Where the two sets overlap the bodies cannot be appended (the volume would count the shared ring twice), so
//! the revolve is refused with a message; where they do not overlap the result is the sum of the rings.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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

fn run(rects: &[[f64; 4]]) -> (Option<Body>, Vec<String>) {
    let polys: Vec<Vec<[f64; 2]>> = rects.iter().map(|[x0, y0, x1, y1]| vec![[*x0, *y0], [*x1, *y0], [*x1, *y1], [*x0, *y1]]).collect();
    run_polys(&polys)
}

fn run_polys(polys: &[Vec<[f64; 2]>]) -> (Option<Body>, Vec<String>) {
    let mut points = vec![r#"{"id":"a1","x":0,"y":-5}"#.to_string(), r#"{"id":"a2","x":0,"y":100}"#.to_string()];
    let mut ents = vec![r#"{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}"#.to_string()];
    for (k, p) in polys.iter().enumerate() {
        for (i, q) in p.iter().enumerate() {
            points.push(format!(r#"{{"id":"r{k}p{i}","x":{},"y":{}}}"#, q[0], q[1]));
        }
        for i in 0..p.len() {
            ents.push(format!(r#"{{"type":"line","id":"r{k}e{i}","p1":"r{k}p{i}","p2":"r{k}p{}"}}"#, (i + 1) % p.len()));
        }
    }
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"revolve","id":"R1","op":"add","sketch":"S1","axis":"ax","angle":360}}]}}"#,
        points.join(","),
        ents.join(",")
    );
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), r.errors.iter().map(|e| format!("{}: {}", e.error.code, e.error.describe())).collect())
}

fn ring(a: f64, b: f64, h: f64) -> f64 {
    std::f64::consts::PI * (b * b - a * a) * h
}

#[test]
fn regions_on_both_sides_whose_rings_overlap_are_refused() {
    for rects in [vec![[2.0, 0.0, 5.0, 10.0], [-6.0, 0.0, -3.0, 10.0]], vec![[2.0, 0.0, 5.0, 10.0], [-5.0, 0.0, -2.0, 10.0]]] {
        let (_, errs) = run(&rects);
        assert_eq!(errs.len(), 1, "{errs:?}");
        assert!(errs[0].starts_with("revolveSidesOverlap"), "{errs:?}");
    }
}

#[test]
fn regions_on_both_sides_with_separate_rings_revolve_to_the_sum() {
    let (b, errs) = run(&[[2.0, 0.0, 4.0, 10.0], [-8.0, 0.0, -6.0, 10.0]]);
    assert!(errs.is_empty(), "{errs:?}");
    let v = ck_topo::mass::mass_props(&b.unwrap()).volume;
    let want = ring(2.0, 4.0, 10.0) + ring(6.0, 8.0, 10.0);
    assert!((v - want).abs() < 1e-3 * want, "{v} vs {want}");
    // rings at different heights along the axis do not overlap either, even at the same radii
    let (b, errs) = run(&[[2.0, 0.0, 5.0, 10.0], [-5.0, 20.0, -2.0, 30.0]]);
    assert!(errs.is_empty(), "{errs:?}");
    let v = ck_topo::mass::mass_props(&b.unwrap()).volume;
    let want = 2.0 * ring(2.0, 5.0, 10.0);
    assert!((v - want).abs() < 1e-3 * want, "{v} vs {want}");
}

/// An L-shaped near region (radius 2 to 8 up to height 3, and 2 to 4 up to height 10) with the far region in its notch: the
/// boxes overlap, the rings do not, so it revolves to the sum. The same far region moved into the leg really overlaps.
#[test]
fn a_far_region_in_the_notch_of_an_l_revolves_but_one_in_the_leg_is_refused() {
    let l = vec![[2.0, 0.0], [8.0, 0.0], [8.0, 3.0], [4.0, 3.0], [4.0, 10.0], [2.0, 10.0]];
    let notch = vec![[-7.0, 5.0], [-5.0, 5.0], [-5.0, 8.0], [-7.0, 8.0]];
    let (b, errs) = run_polys(&[l.clone(), notch]);
    assert!(errs.is_empty(), "{errs:?}");
    let v = ck_topo::mass::mass_props(&b.unwrap()).volume;
    let want = ring(2.0, 8.0, 3.0) + ring(2.0, 4.0, 7.0) + ring(5.0, 7.0, 3.0);
    assert!((v - want).abs() < 1e-3 * want, "{v} vs {want}");
    let leg = vec![[-5.0, 5.0], [-3.0, 5.0], [-3.0, 8.0], [-5.0, 8.0]];
    let (_, errs) = run_polys(&[l.clone(), leg]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].starts_with("revolveSidesOverlap"), "{errs:?}");
    // the same shape on the far side overlaps itself
    let (_, errs) = run_polys(&[l.clone(), l.iter().map(|p| [-p[0], p[1]]).collect()]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].starts_with("revolveSidesOverlap"), "{errs:?}");
}
