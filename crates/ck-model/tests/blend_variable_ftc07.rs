//! The two variable fillets of NIST FTC 07 (`VarFillet1`, `VarFillet3`), rebuilt on stand-in bodies with the same local
//! geometry: a straight edge between two drafted planes (1 deg draft, a 90 deg corner, 11.43 mm tall; 2 deg draft, a
//! 45 deg turn, 2.64 mm tall), convex, and the file's radii in mm (0.5 / 0.5079 in; 0.284 / 0.2804 in) with SolidWorks'
//! smooth transition (`radiusLaw: "smooth"`: the stored faces follow `r0 + (r1 - r0)(3s^2 - 2s^3)` to 3e-7 mm).
//!
//! Reference: the removed volume is the integral along the edge of `A(r(t))`, `A(r) = r^2 (cot(phi/2) - (pi - phi)/2)`
//! the area between the corner and the arc of a section normal to the edge, `phi` the angle between the two faces
//! inside the material. The end faces (the caps) are not normal to the drafted edge, which adds an end term of the
//! first moment of the section times the tilt, different at the two ends only through the radius there: a few 1e-4
//! of the removed volume (measured 4.1e-4 and 2.6e-4 for both laws); the band is 3e-3. The stand-in edge of VarFillet1
//! comes out 11.4335 mm long, the transition length fitted to the stored face (11.4335).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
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

/// A drafted extrude of the closed polygon `pts`, and (when `fillet` is given) a variable fillet of the edge between
/// the sides of segments `e_a` and `e_b` picked at `at`.
fn part(pts: &[(f64, f64)], depth: f64, draft: f64, fillet: Option<(&str, &str, [f64; 3], [f64; 2], &str)>) -> String {
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let lines: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","p1":"p{i}","p2":"p{}","id":"e{}"}}"#, (i + 1) % pts.len(), i + 1)).collect();
    let mut f = format!(
        r#"{{"format":"ck-part","features":[
 {{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth},"draft":{draft}}}"#,
        points.join(","),
        lines.join(",")
    );
    if let Some((a, b, at, radii, law)) = fillet {
        f.push_str(&format!(
            r#",
 {{"type":"fillet","id":"F3","filletType":"variable","radii":[{},{}],"radiusLaw":"{law}","edges":[{{"faces":["F2.S.{a}","F2.S.{b}"],"at":[{},{},{}]}}]}}"#,
            radii[0], radii[1], at[0], at[1], at[2]
        ));
    }
    f.push_str("]}");
    f
}

fn run(src: &str) -> (Vec<String>, Option<Body>) {
    let p = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&p, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().chain(&r.warnings).map(|e| format!("{}:{}", e.feature, e.error.describe())).collect();
    (errs, ex.0.body.clone())
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// Length of the edge between the two named faces and the angle between them inside the material.
fn edge_and_angle(b: &Body, a: &str, c: &str) -> (f64, f64) {
    let (fa, fc) = (b.find_face(a).unwrap(), b.find_face(c).unwrap());
    let e = b.edge_ids().find(|&e| {
        let fs = b.edge_faces(e);
        fs.contains(&fa) && fs.contains(&fc)
    });
    let e = e.expect("edge between the faces");
    let (na, nc) = (b.planar_normal(fa).normalize(), b.planar_normal(fc).normalize());
    (b.edge_length(e), std::f64::consts::PI - na.dot(nc).clamp(-1.0, 1.0).acos())
}

fn check(pts: &[(f64, f64)], depth: f64, draft: f64, faces: (&str, &str), at: [f64; 3], radii: [f64; 2]) {
    let (errs, bare) = run(&part(pts, depth, draft, None));
    assert!(errs.is_empty(), "{errs:?}");
    let bare = bare.unwrap();
    let (len, phi) = edge_and_angle(&bare, &format!("F2.S.{}", faces.0), &format!("F2.S.{}", faces.1));
    let area = |r: f64| r * r * (1.0 / (0.5 * phi).tan() - 0.5 * (std::f64::consts::PI - phi));
    for law in ["linear", "smooth"] {
        let (errs, b) = run(&part(pts, depth, draft, Some((faces.0, faces.1, at, radii, law))));
        assert!(errs.is_empty(), "{law}: {errs:?}");
        let b = b.unwrap();
        let issues = ck_check::validate(&b, 1e-6);
        assert!(issues.is_empty(), "{law}: {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
        assert_eq!(b.num_faces(), bare.num_faces() + 1, "{law}: one blend face");
        assert!(b.face_ids().any(|f| b.face_id_str(f) == "F3.B0"), "{law}: F3.B0");
        // the integral of A(r) along the edge (Simpson)
        let n = 2000;
        let mut acc = 0.0;
        for i in 0..=n {
            let s = i as f64 / n as f64;
            let h = if law == "smooth" { 3.0 * s * s - 2.0 * s * s * s } else { s };
            let r = radii[0] + (radii[1] - radii[0]) * h;
            let w = if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 };
            acc += w * area(r);
        }
        let want = acc * len / n as f64 / 3.0;
        let got = vol(&bare) - vol(&b);
        let rel = (got - want).abs() / want;
        eprintln!("{law}: removed {got:.6} vs section integral {want:.6} (rel {rel:.2e}; edge {len:.4}, angle {:.4} deg)", phi.to_degrees());
        assert!(rel < 3e-3, "{law}: removed {got} vs the section integral {want} (edge {len}, angle {} deg)", phi.to_degrees());
    }
}

/// VarFillet1: a 90 degree corner of a block with a 1 degree draft, 11.43 mm tall, 12.7 mm at the foot, 12.90066 at the top.
#[test]
fn varfillet1_drafted_square_corner() {
    let pts = [(0.0, 0.0), (60.0, 0.0), (60.0, 60.0), (0.0, 60.0)];
    check(&pts, 11.43, 1.0, ("e1", "e2"), [60.0, 0.0, 1.0], [12.7, 12.90066]);
}

/// VarFillet3: a 45 degree turn (a chamfered corner) of a plate with a 2 degree draft, 2.64 mm thick, 7.21360 mm at the
/// foot, 7.12216 at the top.
#[test]
fn varfillet3_drafted_chamfer_corner() {
    let pts = [(0.0, 0.0), (60.0, 0.0), (60.0, 40.0), (50.0, 50.0), (0.0, 50.0)];
    check(&pts, 2.6435, 2.0, ("e2", "e3"), [60.0, 40.0, 0.2], [7.2136, 7.12216]);
}
