//! `extend` on a sheet of more than one face (an L-shaped extrude): the open end of a leg moves out when nothing shared
//! with the other leg has to change, against the closed-form area; a rim whose sides are shared stays refused, and so
//! does an extension that would run into another face.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts, RegenResult};
use ck_model::Part;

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

/// The open polyline `pts` on the front plane, extruded 5 as a sheet `W`, then `more`.
fn run(pts: &[(f64, f64)], more: &str) -> (RegenResult, f64, usize, Vec<String>) {
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let lines: Vec<String> = (1..pts.len()).map(|i| format!(r#"{{"id":"e{i}","type":"line","p1":"p{}","p2":"p{i}"}}"#, i - 1)).collect();
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"surfaceExtrude","id":"W","sketch":"S1","end":"blind","depth":5}}{more}]}}"#,
        points.join(","),
        lines.join(",")
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = ex.0.surfs.iter().find(|(id, _)| id == "W" || id == "X").map(|x| x.1.clone()).expect("a sheet");
    let (area, faces) = (ck_topo::mass::mass_props(&b).area, b.face_ids().count());
    // an open sheet reports its boundary; the caller compares with the sheet as drawn
    let mut issues: Vec<String> = ck_check::validate(&b, 1e-6).iter().map(|i| i.code.to_string()).collect();
    issues.sort();
    (r, area, faces, issues)
}

/// The mid point of the sheet's edge of `face` that is upright (`rim` false) over `at`, or the rim at height 5.
fn pick(pts: &[(f64, f64)], face: &str, rim: bool, at: (f64, f64)) -> [f64; 3] {
    let src = run(pts, "");
    assert!(src.0.errors.is_empty());
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let lines: Vec<String> = (1..pts.len()).map(|i| format!(r#"{{"id":"e{i}","type":"line","p1":"p{}","p2":"p{i}"}}"#, i - 1)).collect();
    let part = Part::from_json(&ck_json::parse(&format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"surfaceExtrude","id":"W","sketch":"S1","end":"blind","depth":5}}]}}"#,
        points.join(","),
        lines.join(",")
    ))
    .unwrap())
    .unwrap();
    let mut ex = Exec(Brep::new());
    regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = &ex.0.surfs.iter().find(|(id, _)| id == "W").unwrap().1;
    for f in b.face_ids().filter(|&f| b.face_id_str(f) == face) {
        for e in b.face_edges(f) {
            let ed = b.edge(e);
            let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
            let m = (p + q).scale(0.5);
            let upright = (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9;
            let over = (m.x - at.0).abs() < 1e-6 && (m.y - at.1).abs() < 1e-6;
            // the height axis of the front plane is z
            if over && ((!rim && upright) || (rim && !upright && (m.z.abs() - 5.0).abs() < 1e-6)) {
                return [m.x, m.y, m.z];
            }
        }
    }
    panic!("no edge of {face} at {at:?}");
}

fn extend(face: &str, at: [f64; 3], d: f64) -> String {
    format!(r#",{{"type":"extend","id":"X","edges":[{{"faces":["{face}"],"at":[{},{},{}]}}],"distance":{d}}}"#, at[0], at[1], at[2])
}

const L: [(f64, f64); 3] = [(10.0, 0.0), (0.0, 0.0), (0.0, 8.0)];

#[test]
fn the_open_end_of_a_leg_moves_out() {
    for (face, end, d) in [("W.S.e1", (10.0, 0.0), 3.0), ("W.S.e2", (0.0, 8.0), 4.5)] {
        let at = pick(&L, face, false, end);
        let (r, area, faces, issues) = run(&L, &extend(face, at, d));
        assert!(r.errors.is_empty(), "{face}: {:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        assert_eq!(faces, 2, "{face}");
        assert_eq!(issues, run(&L, "").3, "{face}: no new fault");
        let want = (18.0 + d) * 5.0;
        assert!((area - want).abs() < 1e-6, "{face}: area {area}, want {want}");
    }
}

#[test]
fn a_side_shared_with_the_other_leg_is_refused() {
    let at = pick(&L, "W.S.e1", true, (5.0, 0.0));
    let (r, area, _, _) = run(&L, &extend("W.S.e1", at, 3.0));
    assert!(r.errors.iter().any(|e| e.error.code == "extendUnsupported"), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    assert!((area - 90.0).abs() < 1e-6, "{area}");
}

#[test]
fn an_extension_into_another_face_is_refused() {
    // a channel whose first leg stops short of the third: 3 more reaches it
    let c = [(2.0, 0.0), (10.0, 0.0), (10.0, 8.0), (0.0, 8.0), (0.0, -4.0)];
    let at = pick(&c, "W.S.e1", false, (2.0, 0.0));
    let (r, area, _, _) = run(&c, &extend("W.S.e1", at, 1.5));
    assert!(r.errors.is_empty(), "short of the face: {:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    assert!((area - (38.0 + 1.5) * 5.0).abs() < 1e-6, "{area}");
    for d in [2.0, 3.0] {
        let (r, area, _, _) = run(&c, &extend("W.S.e1", at, d));
        assert!(r.errors.iter().any(|e| e.error.code == "extendFolds"), "{d}: {:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        assert!((area - 190.0).abs() < 1e-6, "{d}: {area}");
    }
}
