//! Plane cuts of a box through shared vertices: the regular tetrahedron (5,1,1), (5,-1,-1), (3,1,-1), (3,-1,1) cut
//! from the box [1,7] x [-3,3] x [-3,3] by the four half-spaces of its faces (each a 20 x 20 x 10 box on z in [0, 10],
//! turned onto the face's plane and moved to a corner on it). Every cut after the first runs through corners the earlier
//! cuts made, and each stage must be the exact convex polytope, with no `combineLumpDropped`.
//!
//! A box is placed by `center`. A document that writes `origin` for its corner (the bench document this case came from)
//! gets boxes about the world origin, since `origin` on any feature is an editor label that is not read: there the first
//! cut leaves only the corner of [-3,3]^3 beyond the slab, the second slab swallows it whole, and the warning
//! `combineLumpDropped` is the right answer (a lump really is lost). Both are checked against closed forms.

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::Part;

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

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
}

impl Run {
    fn codes(&self) -> Vec<String> {
        self.result.errors.iter().chain(&self.result.warnings).map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
}

fn run(rules: Option<u32>, features: &[String]) -> Run {
    let head = rules.map_or(String::new(), |r| format!(r#""bodyRules":{r},"#));
    let src = format!(r#"{{"format":"ck-part","version":1,{head}"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.0.body.clone() }
}

const S: f64 = 0.5773502691896258;
const A1: f64 = 125.26438968275465;
const A2: f64 = 54.735610317245346;

/// The cuts of the bench document: (rotation axis, angle in degrees, translation).
const CUTS: [([f64; 3], f64, [f64; 3]); 4] = [
    ([S, -S, 0.0], A1, [5.0, -1.0, -1.0]),
    ([-S, -S, 0.0], A2, [5.0, 1.0, 1.0]),
    ([S, S, 0.0], A2, [5.0, 1.0, 1.0]),
    ([-S, S, 0.0], A1, [5.0, 1.0, 1.0]),
];

/// The box and the first `n` cuts. `placed`: the boxes as meant (`center`); otherwise as the bench document writes them
/// (`origin`, which is not read: the boxes sit about the world origin).
fn features(n: usize, placed: bool) -> Vec<String> {
    let (tet, cut) = if placed { (r#""center":[4,0,0]"#, r#""center":[0,0,5]"#) } else { (r#""origin":[1,-3,-3]"#, r#""origin":[-10,-10,0]"#) };
    let mut f = vec![format!(r#"{{"type":"box","id":"F1","op":"newBody",{tet},"size":[6,6,6],"body":"Tet"}}"#)];
    for (i, (ax, ang, t)) in CUTS.iter().take(n).enumerate() {
        let id = 2 + 3 * i;
        f.push(format!(r#"{{"type":"box","id":"F{id}","op":"newBody",{cut},"size":[20,20,10],"body":"Cut{i}"}}"#));
        f.push(format!(
            r#"{{"type":"moveBody","id":"F{}","bodies":[{{"body":"Cut{i}"}}],"rotate":{{"axis":[{},{},{}],"origin":[0,0,0],"angle":{ang}}},"translate":[{},{},{}]}}"#,
            id + 1,
            ax[0],
            ax[1],
            ax[2],
            t[0],
            t[1],
            t[2]
        ));
        f.push(format!(r#"{{"type":"combine","id":"F{}","op":"cut","target":{{"body":"Tet"}},"tools":[{{"body":"Cut{i}"}}],"body":"Tet"}}"#, id + 2));
    }
    f
}

fn close(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= 1e-9 * want.max(1.0), "{what}: got {got}, want {want}");
}

/// Each stage of the placed cuts against its closed form. With u = x-1, v = y+3, w = z+3 the box is the cube [0,6]^3.
/// Cut 1 keeps x+y+z >= 3 (u+v+w >= 8): 216 less the corner simplex 8^3/6 with its three overhangs 3 * 2^3/6, so
/// 216 - 256/3 + 4 = 404/3. Cut 2 keeps -x+y+z <= -3 and cut 3 x-y+z <= 5: 224/3 and 32 (the four-plane polytopes, by
/// the same inclusion-exclusion; cross-checked by a convex hull of the plane triple points). Cut 4 leaves the regular
/// tetrahedron of edge 2*sqrt(2): volume |det(b-a, c-a, d-a)|/6 = |-16|/6 = 8/3, area 4 * (sqrt(3)/4) * 8 = 8*sqrt(3).
#[test]
fn shared_vertex_cuts_are_exact_at_every_stage() {
    let want_volume = [216.0, 404.0 / 3.0, 224.0 / 3.0, 32.0, 8.0 / 3.0];
    let want_faces = [6, 7, 7, 6, 4];
    for rules in [None, Some(2)] {
        for n in 0..=4 {
            let r = run(rules, &features(n, true));
            assert!(r.codes().is_empty(), "rules {rules:?} cuts {n}: {:?}", r.codes());
            let b = r.body.as_ref().expect("a body");
            assert_eq!(b.num_lumps(), 1, "rules {rules:?} cuts {n}");
            assert_eq!(b.num_faces(), want_faces[n], "rules {rules:?} cuts {n}");
            assert!(ck_check::validate(b, 1e-6).is_empty(), "rules {rules:?} cuts {n}: invalid body");
            close(ck_topo::mass::mass_props(b).volume, want_volume[n], &format!("rules {rules:?} cuts {n} volume"));
        }
        let r = run(rules, &features(4, true));
        let b = r.body.as_ref().unwrap();
        close(ck_topo::mass::mass_props(b).area, 8.0 * 3f64.sqrt(), "tetrahedron area");
        // the corners are the tetrahedron's
        let mut corners: Vec<[f64; 3]> = b.vertices.iter().map(|v| [v.p.x, v.p.y, v.p.z]).collect();
        corners.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let want = [[3.0, -1.0, 1.0], [3.0, 1.0, -1.0], [5.0, -1.0, -1.0], [5.0, 1.0, 1.0]];
        assert_eq!(corners.len(), 4);
        for (g, w) in corners.iter().zip(want) {
            assert!((0..3).all(|i| (g[i] - w[i]).abs() < 1e-9), "{g:?} vs {w:?}");
        }
    }
}

/// The document as written (boxes about the world origin): the first cut removes the slab |x+y+z-3| <= 5*sqrt(3) from
/// [-3,3]^3 and keeps only the corner simplex x+y+z <= 3 - 5*sqrt(3) at (-3,-3,-3), of leg L = 12 - 5*sqrt(3) and volume
/// L^3/6. The second slab, |-x+y+z+3| <= 5*sqrt(3) about (5,1,1), holds all four of that simplex's corners (-x+y+z at
/// them: -3, -3-L, -3+L, -3+L, all within 5*sqrt(3) of -3), so nothing is left: the lump is truly dropped, the warning
/// says so and no body comes back.
#[test]
fn a_real_drop_still_warns_and_returns_nothing() {
    let l = 12.0 - 5.0 * 3f64.sqrt();
    assert!(l < 5.0 * 3f64.sqrt());
    for rules in [None, Some(2)] {
        let r = run(rules, &features(1, false));
        assert!(r.codes().is_empty(), "{:?}", r.codes());
        let b = r.body.as_ref().unwrap();
        assert_eq!((b.num_lumps(), b.num_faces()), (1, 4));
        close(ck_topo::mass::mass_props(b).volume, l * l * l / 6.0, "corner simplex volume");

        let r = run(rules, &features(2, false));
        assert_eq!(r.codes(), vec!["F7:combineLumpDropped".to_string()], "rules {rules:?}");
        assert!(r.body.is_none(), "rules {rules:?}: a body came back");
    }
}
