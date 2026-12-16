//! `extend` on a B-spline sheet (ck-ops surfacing/extend/spline.rs): a `surfacePatch` sheet extended across one side
//! by a distance with the natural shape. Each success is re-measured here without the construction:
//! - the old region is the old surface (a grid, to 1e-9);
//! - the join at the old edge, by the `continuity` request on two sheets knitted along it (the old face and a sheet
//!   over the new strip of the extended surface): gap, angle and curvature (G2);
//! - the length across the old edge at its middle (chord sums on the result);
//! and each refusal for its code.
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use ck_topo::body::Body;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

struct Run {
    /// (feature, code, detail)
    errors: Vec<(String, String, String)>,
    brep: Brep,
}

fn run(features: &[String]) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut ex);
    let errors = r.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone(), ck_json::to_string(&Json::Obj(e.error.params.clone())))).collect();
    Run { errors, brep: ex.brep }
}

/// A domed 5 x 5 bicubic `surfacePatch` sheet over x, y in [0, 30] (face `F1.S.top`).
const Z: [[f64; 5]; 5] = [[0., 1., 2., 1., 0.], [1., 3., 4., 3., 1.], [2., 4., 6., 4., 2.], [2., 4., 5., 4., 2.], [1., 2., 3., 2., 1.]];

fn patch() -> String {
    let rows: Vec<String> = (0..5).map(|i| format!("[{}]", (0..5).map(|j| format!("[{},{},{}]", 7.5 * i as f64, 7.5 * j as f64, Z[i][j])).collect::<Vec<_>>().join(","))).collect();
    format!(r#"{{"type":"surfacePatch","id":"F1","points":[{}]}}"#, rows.join(","))
}

fn extend(at: [f64; 3], extra: &str) -> String {
    format!(r#"{{"type":"extend","id":"F2","edges":[{{"faces":["F1.S.top"],"at":[{},{},{}]}}]{extra}}}"#, at[0], at[1], at[2])
}

fn sheet<'a>(r: &'a Run, face: &str) -> &'a Body {
    &r.brep.surfs.iter().find(|(_, b)| b.find_face(face).is_some()).unwrap_or_else(|| panic!("no surface with {face}")).1
}

fn spline(b: &Body, face: &str) -> BSplineSurface {
    let f = b.find_face(face).unwrap();
    let Surface::BSpline(s) = &b.face(f).surface else { panic!("{face} is not a spline face") };
    (**s).clone()
}

/// Knit two sheets and run the `continuity` request on the edge between them: max [gap, angle, g2] over the four
/// orientations, keeping the orientation the request judges whole with the smallest angle.
fn continuity(a: &Body, b: &Body, face: &str) -> [f64; 3] {
    let knit = ck_ops::surfacing::knit::knit(&[a.clone(), b.clone()], false, 0.01).expect("knit the two sheets");
    let msg = ck_json::parse(&format!(r#"{{"type":"continuity","refs":[{{"kind":"face","id":"{face}"}}],"required":"G2"}}"#)).unwrap();
    let faces: Vec<_> = knit.face_ids().collect();
    let mut best: Option<[f64; 3]> = None;
    for flips in 0..4u32 {
        let mut k = knit.clone();
        for (i, &f) in faces.iter().enumerate() {
            if flips & (1 << i) != 0 {
                k.faces[f.idx()].sense = !k.faces[f.idx()].sense;
            }
        }
        let rep = ck_ops::continuity::reply(&k, &msg);
        let edges = rep.get("edges").and_then(|e| e.as_arr()).unwrap();
        let shared: Vec<&Json> = edges.iter().filter(|e| e.get("faces").and_then(|f| f.as_arr()).map_or(0, |f| f.len()) == 2).collect();
        assert_eq!(shared.len(), 1, "one shared edge: {}", ck_json::to_string(&rep));
        let samples = shared[0].get("samples").and_then(|s| s.as_arr()).unwrap();
        assert!(samples.iter().any(|s| s.get_f64("angle").is_some()), "the continuity request measured nothing: {}", ck_json::to_string(shared[0]));
        let mx = |k: &str| samples.iter().filter_map(|s| s.get_f64(k)).fold(0.0f64, f64::max);
        let got = [mx("gap"), mx("angle"), mx("g2")];
        if best.map_or(true, |b| got[1] < b[1]) {
            best = Some(got);
        }
    }
    best.unwrap()
}

/// Length of the iso-line at `v` from `u0` to `u1` (chord sums, 4096 pieces).
fn len_u(s: &BSplineSurface, u0: f64, u1: f64, v: f64) -> f64 {
    let n = 4096;
    (0..n).map(|k| s.eval(u0 + (u1 - u0) * k as f64 / n as f64, v).dist(s.eval(u0 + (u1 - u0) * (k + 1) as f64 / n as f64, v))).sum()
}

#[test]
fn a_patch_extended_by_a_distance_continues_with_g2() {
    let base = run(&[patch()]);
    assert!(base.errors.is_empty(), "{:?}", base.errors);
    let old_sheet = sheet(&base, "F1.S.top").clone();
    let old = spline(&old_sheet, "F1.S.top");
    // the side at x = 0 (u = 0), extended by 6
    let r = run(&[patch(), extend([0.0, 15.0, 2.0], r#","distance":6"#)]);
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let b = sheet(&r, "F1.S.top");
    assert_eq!(b.face_ids().count(), 1);
    let ext = spline(b, "F1.S.top");
    let ((u0, u1), (v0, v1)) = ext.domain();
    assert!(u0 < 0.0 && u1 == 1.0 && v0 == 0.0 && v1 == 1.0, "{:?}", ext.domain());
    // the old region is unchanged
    for i in 0..=20 {
        for j in 0..=20 {
            let (u, v) = (i as f64 / 20.0, j as f64 / 20.0);
            assert!(ext.eval(u, v).dist(old.eval(u, v)) < 1e-9);
        }
    }
    // the distance across the old edge at its middle
    let d = len_u(&ext, u0, 0.0, 0.5);
    assert!((d - 6.0).abs() < 1e-6, "length across {d}");
    // G2 at the old edge, by the continuity request: the old face against a sheet over the new strip
    let strip = ck_ops::patch_solid::patch_sheet("S", &ext, Some(((u0, 0.0), (0.0, 1.0)))).unwrap();
    let [gap, angle, g2] = continuity(&old_sheet, &strip, "F1.S.top");
    eprintln!("continuity at the old edge: gap {gap:e}, angle {angle:e} deg, curvature {g2:e}");
    assert!(gap < 1e-6 && angle < 1e-3 && g2 < 1e-3, "gap {gap} angle {angle} g2 {g2}");
}

#[test]
fn a_patch_extension_that_cannot_be_trusted_is_refused() {
    // across u the patch is (10 (u - u^3), 10 v, 5 u^2): carried on below u = 0 it turns back at u = -1/sqrt 3
    let xs = [0.0, 1.0 / 3.0, 2.0 / 3.0, 0.0];
    let zs = [0.0, 0.0, 1.0 / 3.0, 1.0];
    let rows: Vec<String> = (0..4).map(|i| format!("[[{},0,{}],[{},10,{}]]", 10.0 * xs[i], 5.0 * zs[i], 10.0 * xs[i], 5.0 * zs[i])).collect();
    let turn = format!(r#"{{"type":"surfacePatch","id":"F1","degreeU":3,"degreeV":1,"points":[{}]}}"#, rows.join(","));
    let ok = run(&[turn.clone(), extend([0.0, 5.0, 0.0], r#","distance":3"#)]);
    assert!(ok.errors.is_empty(), "{:?}", ok.errors);
    let r = run(&[turn, extend([0.0, 5.0, 0.0], r#","distance":12"#)]);
    assert_eq!(r.errors.iter().map(|e| e.1.as_str()).collect::<Vec<_>>(), vec!["extendFolds"], "{:?}", r.errors);
    // a distance not above 0
    let r = run(&[patch(), extend([0.0, 15.0, 2.0], r#","distance":-2"#)]);
    assert_eq!(r.errors.iter().map(|e| e.1.as_str()).collect::<Vec<_>>(), vec!["invalidValue"], "{:?}", r.errors);
    // a shape the feature does not know
    let r = run(&[patch(), extend([0.0, 15.0, 2.0], r#","distance":2,"shape":"bogus""#)]);
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
}

#[test]
fn the_other_shapes_continue_the_patch_with_g1_or_g2() {
    // linear and reflective: G1 at the old edge (gap and angle by the continuity request); soft: G2 as well. The old
    // region unchanged, the length across 6; linear: the strip at the middle is straight
    let base = run(&[patch()]);
    let old_sheet = sheet(&base, "F1.S.top").clone();
    let old = spline(&old_sheet, "F1.S.top");
    for shape in ["linear", "reflective", "soft"] {
        let r = run(&[patch(), extend([0.0, 15.0, 2.0], &format!(r#","distance":6,"shape":"{shape}""#))]);
        assert!(r.errors.is_empty(), "{shape}: {:?}", r.errors);
        let b = sheet(&r, "F1.S.top");
        assert_eq!(b.face_ids().count(), 1);
        let ext = spline(b, "F1.S.top");
        let ((u0, _), _) = ext.domain();
        assert!(u0 < 0.0);
        for i in 0..=20 {
            for j in 0..=20 {
                let (u, v) = (i as f64 / 20.0, j as f64 / 20.0);
                assert!(ext.eval(u, v).dist(old.eval(u, v)) < 1e-9, "{shape}");
            }
        }
        let d = len_u(&ext, u0, 0.0, 0.5);
        assert!((d - 6.0).abs() < 1e-6, "{shape}: length across {d}");
        let strip = ck_ops::patch_solid::patch_sheet("S", &ext, Some(((u0, 0.0), (0.0, 1.0)))).unwrap();
        let [gap, angle, g2] = continuity(&old_sheet, &strip, "F1.S.top");
        eprintln!("{shape}: continuity at the old edge: gap {gap:e}, angle {angle:e} deg, curvature {g2:e}");
        assert!(gap < 1e-6 && angle < 1e-3, "{shape}: gap {gap} angle {angle}");
        if shape == "soft" {
            assert!(g2 < 1e-3, "soft: curvature {g2}");
        }
        // and by one-sided differences across the edge u = 0, the strip at u < 0 against the old face at u > 0 (the
        // continuity request reads the strip's edge from the old face's knot span here, so it cannot tell): the tangent
        // across (h = 1e-6) and the second derivative across (second differences at h = 1e-3 and 5e-4, extrapolated)
        let mut d2 = 0.0f64;
        for j in 0..=10 {
            let v = j as f64 / 10.0;
            let p = old.eval(0.0, v);
            let h = 1e-6;
            let (ti, to) = ((old.eval(h, v) - p) * (1.0 / h), (p - ext.eval(-h, v)) * (1.0 / h));
            assert!(ti.dist(to) < 1e-4 * ti.len(), "{shape}: the tangent across jumps at v = {v}");
            // one-sided second differences are S'' + h S''' + O(h^2): extrapolated from h and h / 2 to O(h^2)
            let sd = |s: &BSplineSurface, h: f64| (s.eval(2.0 * h, v) - s.eval(h, v) * 2.0 + p) * (1.0 / (h * h));
            let rich = |s: &BSplineSurface, h: f64| sd(s, h / 2.0) * 2.0 - sd(s, h);
            let (si, so) = (rich(&old, 1e-3), rich(&ext, -1e-3));
            d2 = d2.max(si.dist(so) / si.len().max(1.0));
        }
        eprintln!("{shape}: second difference across the edge differs by {d2:e} (relative)");
        if shape == "soft" {
            assert!(d2 < 1e-3, "soft: not C2 across the edge ({d2})");
        } else if shape == "linear" {
            assert!(d2 > 1e-2, "linear: expected a change of curvature across the edge ({d2})");
        }
        if shape == "linear" {
            let (p, q) = (ext.eval(0.0, 0.5), ext.eval(u0, 0.5));
            for k in 1..10 {
                let x = ext.eval(u0 * k as f64 / 10.0, 0.5);
                let off = (x - p).cross(q - p).len() / (q - p).len();
                assert!(off < 1e-9, "linear: the strip bends by {off}");
            }
        }
    }
}
