//! A spline that crosses itself does not bound a region: the feature is refused by name, not built into a solid whose
//! faces run through each other (issue: a gear outline whose root fillets overlapped was accepted with no error).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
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

/// A notch outline: a spline down to the root and up again, closed by a line across the top. `root` are the x of the two
/// root points, in the order the spline visits them.
fn run(root: [f64; 2], tail: &str) -> (Option<String>, bool) {
    let src = format!(
        r#"{{"format":"ck-part","version":1,"name":"notch","features":[
  {{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[
     {{"id":"a","x":0,"y":10}},{{"id":"b","x":2,"y":4}},{{"id":"c","x":{},"y":0}},{{"id":"d","x":{},"y":0}},
     {{"id":"e","x":6,"y":4}},{{"id":"f","x":8,"y":10}}],
   "entities":[{{"type":"spline","id":"e1","pts":["a","b","c","d","e","f"]}},{{"type":"line","id":"e2","p1":"f","p2":"a"}}],
   "constraints":[]}},
  {{"type":"extrude","id":"E2","op":"add","sketch":"S1","end":"blind","depth":5{tail}}}
 ]}}"#,
        root[0], root[1]
    );
    let p = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&p, &RegenOpts::default(), &mut ex);
    (res.errors.iter().find(|e| e.feature == "E2").map(|e| e.error.code.clone()), ex.0.body.is_some())
}

#[test]
fn a_spline_that_doubles_back_is_refused() {
    for tail in ["", r#","regions":["e1"]"#] {
        assert_eq!(run([4.2, 3.8], tail), (Some("profileSelfIntersect".into()), false), "{tail}");
    }
}

#[test]
fn the_same_outline_without_the_loop_builds() {
    for tail in ["", r#","regions":["e1"]"#] {
        assert_eq!(run([3.8, 4.2], tail), (None, true), "{tail}");
    }
}

#[test]
fn a_thin_wall_along_a_crossing_spline_names_the_crossing() {
    for side in ["inside", "outside", "both"] {
        let tail = format!(r#","thin":{{"thickness":0.2,"side":"{side}"}}"#);
        assert_eq!(run([4.2, 3.8], &tail), (Some("profileSelfIntersect".into()), false), "{side}");
        assert_eq!(run([3.8, 4.2], &tail), (None, true), "{side}");
    }
}

/// One flank of a 20 tooth, module 2, 30 degree gear as (radius, angle from the tooth's middle), tip to root, its last four
/// points the root fillet: with a fillet of 0.3 modules, which passes the middle of the gap (9 degrees, 0.15708 rad) and so
/// runs into the next tooth's, and with one small enough to leave a land between the two.
const CROSSED: [(f64, f64); 13] = [
    (22.0, 0.01352080),
    (21.331309, 0.03670568),
    (20.700976, 0.05730870),
    (20.112609, 0.07526192),
    (19.569994, 0.09053438),
    (19.077033, 0.10314295),
    (18.637669, 0.11316307),
    (18.255771, 0.12073861),
    (17.935010, 0.12608913),
    (17.761283, 0.13048568),
    (17.621697, 0.13782397),
    (17.531292, 0.14737235),
    (17.5, 0.15810799),
];
const FITTED: [(f64, f64); 13] = [
    (22.0, 0.01352080),
    (21.305875, 0.03756180),
    (20.653322, 0.05881143),
    (20.046402, 0.07719566),
    (19.489378, 0.09268463),
    (18.986643, 0.10530565),
    (18.542613, 0.11515630),
    (18.161593, 0.12241584),
    (17.847620, 0.12735308),
    (17.709115, 0.13072132),
    (17.597494, 0.13647315),
    (17.525082, 0.14401165),
    (17.5, 0.15250820),
];

/// The whole outline: an arc over each tip, one spline down a flank, over the root and up the next flank. Returns the
/// refusal code, the solid's volume, whether the checks find anything wrong, and the area of the polygon through the points.
fn gear(flank: &[(f64, f64)]) -> (Option<String>, Option<f64>, Vec<String>, f64) {
    let z = 20;
    let tau = std::f64::consts::TAU / z as f64;
    let (mut pts, mut ents, mut poly) = (vec![r#"{"id":"c","x":0,"y":0}"#.to_string()], vec![], vec![]);
    for k in 0..z {
        let phi = k as f64 * tau;
        for (s, sign) in [("l", -1.0), ("u", 1.0)] {
            for (i, &(r, a)) in flank.iter().enumerate() {
                let t = phi + sign * a;
                pts.push(format!(r#"{{"id":"{s}{k}_{i}","x":{},"y":{}}}"#, r * t.cos(), r * t.sin()));
            }
        }
        let n = (k + 1) % z;
        let down = (0..flank.len()).map(|i| format!(r#""u{k}_{i}""#));
        let up = (0..flank.len()).rev().map(|i| format!(r#""l{n}_{i}""#));
        ents.push(format!(r#"{{"type":"arc","id":"t{k}","c":"c","p1":"l{k}_0","p2":"u{k}_0"}}"#));
        ents.push(format!(r#"{{"type":"spline","id":"g{k}","pts":[{}]}}"#, down.chain(up).collect::<Vec<_>>().join(",")));
        poly.extend((-8..=8).map(|i| (22.0, phi + flank[0].1 * i as f64 / 8.0)));
        poly.extend(flank.iter().map(|&(r, a)| (r, phi + a)));
        poly.extend(flank.iter().rev().map(|&(r, a)| (r, phi + tau - a)));
    }
    let area: f64 = (0..poly.len())
        .map(|i| {
            let ((r0, a0), (r1, a1)) = (poly[i], poly[(i + 1) % poly.len()]);
            r0 * r1 * (a1 - a0).sin() / 2.0
        })
        .sum();
    let src = format!(
        r#"{{"format":"ck-part","version":1,"name":"gear","features":[
  {{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}},
  {{"type":"extrude","id":"E2","op":"add","sketch":"S1","end":"blind","depth":10}}]}}"#,
        pts.join(","),
        ents.join(",")
    );
    let p = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&p, &RegenOpts::default(), &mut ex);
    let code = res.errors.first().map(|e| e.error.code.clone());
    let b = ex.0.body.as_ref();
    let issues = b.map(|b| ck_check::validate(b, ck_model::features::TOL).iter().map(|i| i.code.to_string()).collect()).unwrap_or_default();
    (code, b.map(|b| ck_topo::mass::mass_props(b).volume), issues, area)
}

#[test]
fn a_gear_whose_root_fillets_overlap_is_refused_and_one_whose_fillets_fit_is_a_valid_solid() {
    let (code, vol, _, _) = gear(&CROSSED);
    assert_eq!((code.as_deref(), vol), (Some("profileSelfIntersect"), None));
    let (code, vol, issues, area) = gear(&FITTED);
    assert_eq!(code, None);
    assert!(issues.is_empty(), "{issues:?}");
    let v = vol.unwrap();
    assert!((v / (10.0 * area) - 1.0).abs() < 1e-3, "volume {v}, polygon {}", 10.0 * area);
}
