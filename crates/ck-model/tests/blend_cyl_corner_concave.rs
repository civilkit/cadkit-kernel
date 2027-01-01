//! A concave corner of two planes and a cylinder, all three edges rounded at one radius: a rib standing on a plate runs into a
//! cylindrical boss on the same plate (the plate/boss rim arc, the rib wall/plate line and the rib wall/boss line meet at one
//! vertex, all concave). The rolling ball touches the plate, the wall and the boss at once: a sphere patch fills the corner.
//! Checks: valid solid, no warning, the sphere face present, G1 across its edges; each round alone against an independent
//! quadrature of its section, and the corner's share of the volume bounded.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Out {
    body: Option<Body>,
    errors: Vec<String>,
    warnings: Vec<String>,
}

fn run(feats: &[String]) -> Out {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    let f = |v: &Vec<regen::RegenError>| v.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect();
    Out { body: br.body, errors: f(&r.errors), warnings: f(&r.warnings) }
}

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

const FRONT: &str = r#"{"kind":"std","id":"front"}"#;

/// Plate 200 x 200 x 20, boss radius 50 to z 60, rib 40 wide to z 40 from the boss axis out to x 100; picks at radius `r`.
fn part(r: f64, picks: &[usize]) -> Vec<String> {
    let all = [
        r#"{"faces":["F2.C1","F5.S.e1"],"at":[-8.682408883,-49.240387650,20]}"#.to_string(),
        r#"{"faces":["F2.C1","F8.S.e1"],"at":[80,-20,20]}"#.to_string(),
        r#"{"faces":["F8.S.e1","F5.S.e1"],"at":[45.8257569,-20,30]}"#.to_string(),
        r#"{"faces":["F2.C1","F8.S.e3"],"at":[80,20,20]}"#.to_string(),
        r#"{"faces":["F8.S.e3","F5.S.e1"],"at":[45.8257569,20,30]}"#.to_string(),
    ];
    let edges: Vec<String> = picks.iter().map(|&i| all[i].clone()).collect();
    vec![
        rect("F1", FRONT, -100.0, -100.0, 100.0, 100.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.into(),
        r#"{"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"front"},"offset":20}"#.into(),
        r#"{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":50}],"constraints":[]}"#.into(),
        r#"{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":40}"#.into(),
        r#"{"type":"plane","id":"F6","mode":"offset","base":{"kind":"std","id":"front"},"offset":20}"#.into(),
        rect("F7", r#"{"kind":"feature","id":"F6"}"#, 0.0, -20.0, 100.0, 20.0),
        r#"{"type":"extrude","id":"F8","op":"add","sketch":"F7","end":"blind","depth":20}"#.into(),
    ]
    .into_iter()
    .chain((!edges.is_empty()).then(|| format!(r#"{{"type":"fillet","id":"F9","radius":{r},"edges":[{}]}}"#, edges.join(","))))
    .collect()
}

/// Largest normal jump (degrees) across the edges of the faces of `feature` whose role starts with `V`, and their number.
fn patch_g1(b: &Body, feature: &str) -> (f64, usize) {
    let pre = format!("{feature}.V");
    let mut worst = 0.0f64;
    let n = b.face_ids().filter(|&f| b.face_id_str(f).starts_with(&pre)).count();
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.iter().any(|&f| b.face_id_str(f).starts_with(&pre)) {
            continue;
        }
        let ed = b.edge(e);
        for k in 1..20 {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 20.0);
            let nn: Vec<ck_geom::Vec3> = fs
                .iter()
                .map(|&f| {
                    let (u, v) = b.face(f).surface.closest_param(p);
                    b.outward_normal(f, u, v).normalize()
                })
                .collect();
            worst = worst.max(nn[0].dot(nn[1]).clamp(-1.0, 1.0).acos().to_degrees());
        }
    }
    (worst, n)
}

#[test]
fn rib_into_boss_corner_rounds_with_a_sphere() {
    for r in [2.0, 3.0, 5.0] {
        let o = run(&part(r, &[0, 1, 2]));
        assert!(o.errors.is_empty(), "r {r}: {:?}", o.errors);
        assert!(o.warnings.is_empty(), "r {r}: {:?}", o.warnings);
        let b = o.body.unwrap();
        let issues: Vec<_> = ck_check::validate(&b, 1e-6).iter().map(|i| i.code).collect();
        assert!(issues.is_empty(), "r {r}: {issues:?}");
        let v = ck_topo::mass::mass_props(&b).volume;
        // the material added: the three rounds alone (each checked against its own section integral below) plus the
        // corner's share, which is small (of the order of r^3) and negative (the rounds alone overlap at the vertex)
        let base = ck_topo::mass::mass_props(&run(&part(r, &[])).body.unwrap()).volume;
        let singles: f64 = (0..3).map(|k| ck_topo::mass::mass_props(&run(&part(r, &[k])).body.unwrap()).volume - base).sum();
        let share = v - base - singles;
        assert!(share < 0.0 && share > -0.3 * r * r * r, "r {r}: corner share {share}");
        let added = v - base;
        // the corner is a sphere patch, tangent to the three rounds it meets
        let (g1, nv) = patch_g1(&b, "F9");
        assert_eq!(nv, 1, "r {r}: one vertex blend face");
        assert!(g1 < 0.05, "r {r}: normals jump {g1} degrees across the corner patch");
        eprintln!("r {r}: volume {v:.6} added {added:.6} corner share {share:.6} g1 {g1:.4} faces {}", b.num_faces());
    }
}

/// The material a single round adds, by an independent quadrature of its section (not the B-rep): the plate/boss rim round
/// is its square-minus-quarter-disc section in the (radius, height) plane swept round the boss between the two rib walls
/// (at radius `rho` the walls `y = +-20` stand at the angle `asin(20 / rho)`), and the rib wall/boss round is its plane
/// section (between the wall `y = -20`, the boss circle and the ball's circle) times the 20 mm of the rib's height.
fn single_round_volume(pick: usize, r: f64) -> f64 {
    let n = 2000;
    let h = r / n as f64;
    let mut v = 0.0;
    match pick {
        0 => {
            for i in 0..n {
                for j in 0..n {
                    let (a, b) = ((i as f64 + 0.5) * h, (j as f64 + 0.5) * h); // from the rim: out from the boss, up
                    if (a - r).hypot(b - r) > r {
                        let rho = 50.0 + a;
                        v += (2.0 * std::f64::consts::PI - 2.0 * (20.0 / rho).asin()) * rho * h * h;
                    }
                }
            }
        }
        1 => {
            // at `s` out from the rib's wall the round is this high, and runs from the plate's end to the boss's wall
            for i in 0..100 * n {
                let s = (i as f64 + 0.5) * h / 100.0;
                let high = r - (r * r - (r - s) * (r - s)).sqrt();
                v += high * (100.0 - (50.0f64 * 50.0 - (20.0 + s) * (20.0 + s)).sqrt()) * h / 100.0;
            }
        }
        _ => {
            // ball centre: r below the wall, r out from the boss
            let cy = -20.0 - r;
            let cx = ((50.0 + r) * (50.0 + r) - cy * cy).sqrt();
            let vx = (50.0f64 * 50.0 - 400.0).sqrt();
            let t2 = (cx * 50.0 / (50.0 + r), cy * 50.0 / (50.0 + r));
            let (x0, x1) = (t2.0.min(vx) - 1.0, cx.max(vx) + 1.0);
            let m = 4000;
            let hx = (x1 - x0) / m as f64;
            let hy = (r + 1.0) / m as f64;
            for i in 0..m {
                for j in 0..m {
                    let (x, y) = (x0 + (i as f64 + 0.5) * hx, -20.0 - (j as f64 + 0.5) * hy);
                    // in the open (below the wall, outside the boss), on the corner's side of the ball's two radii to its
                    // contact points, outside the ball
                    let outside_boss = x * x + y * y > 2500.0;
                    let side_wall = x < cx; // the wall's contact point lies straight above the centre
                    let side_boss = (x - cx) * (t2.1 - cy) - (y - cy) * (t2.0 - cx) >= 0.0; // left of centre -> boss contact
                    if outside_boss && side_wall && side_boss && (x - cx).hypot(y - cy) > r {
                        v += hx * hy;
                    }
                }
            }
            v *= 20.0;
        }
    }
    v
}

/// The rib right across the boss: the rim is two arcs, each with a corner at both ends (four corners).
fn part_through(r: f64) -> Vec<String> {
    let mut f = part(r, &[]);
    f[6] = rect("F7", r#"{"kind":"feature","id":"F6"}"#, -100.0, -20.0, 100.0, 20.0);
    let x = 45.8257569;
    let mut e = vec![
        r#"{"faces":["F2.C1","F5.S.e1"],"at":[0,-50,20]}"#.to_string(),
        r#"{"faces":["F2.C1","F5.S.e1"],"at":[0,50,20]}"#.to_string(),
    ];
    for (sx, sy, w) in [(1.0, -1.0, "e1"), (-1.0, -1.0, "e1"), (1.0, 1.0, "e3"), (-1.0, 1.0, "e3")] {
        e.push(format!(r#"{{"faces":["F2.C1","F8.S.{w}"],"at":[{},{},20]}}"#, sx * 80.0, sy * 20.0));
        e.push(format!(r#"{{"faces":["F8.S.{w}","F5.S.e1"],"at":[{},{},30]}}"#, sx * x, sy * 20.0));
    }
    f.push(format!(r#"{{"type":"fillet","id":"F9","radius":{r},"edges":[{}]}}"#, e.join(",")));
    f
}

#[test]
fn four_corners_of_a_rib_across_the_boss() {
    for r in [2.0, 6.35] {
        let o = run(&part_through(r));
        assert!(o.errors.is_empty(), "r {r}: {:?}", o.errors);
        let b = o.body.unwrap();
        let issues: Vec<_> = ck_check::validate(&b, 1e-6).iter().map(|i| i.code).collect();
        assert!(issues.is_empty(), "r {r}: {issues:?}");
        let (g1, nv) = patch_g1(&b, "F9");
        assert_eq!(nv, 4, "r {r}: four vertex blend faces");
        assert!(g1 < 0.05, "r {r}: normals jump {g1} degrees");
    }
}

/// Both corners at the two ends of the rim arc (the rib's two walls).
#[test]
fn both_corners_of_the_rim_arc() {
    for r in [2.0, 3.0] {
        let o = run(&part(r, &[0, 1, 2, 3, 4]));
        assert!(o.errors.is_empty(), "r {r}: {:?}", o.errors);
        let b = o.body.unwrap();
        let issues: Vec<_> = ck_check::validate(&b, 1e-6).iter().map(|i| i.code).collect();
        assert!(issues.is_empty(), "r {r}: {issues:?}");
        let (g1, nv) = patch_g1(&b, "F9");
        assert_eq!(nv, 2, "r {r}: two vertex blend faces");
        assert!(g1 < 0.05, "r {r}: normals jump {g1} degrees");
    }
}

#[test]
fn each_round_alone_matches_its_section_integral() {
    let r = 2.0;
    let base = ck_topo::mass::mass_props(&run(&part(r, &[])).body.unwrap()).volume;
    for pick in 0..3 {
        let o = run(&part(r, &[pick]));
        assert!(o.errors.is_empty(), "pick {pick}: {:?}", o.errors);
        let added = ck_topo::mass::mass_props(o.body.as_ref().unwrap()).volume - base;
        let want = single_round_volume(pick, r);
        eprintln!("pick {pick}: added {added:.5} section integral {want:.5}");
        assert!((added - want).abs() <= 1e-3 * want, "pick {pick}: added {added} vs section integral {want}");
    }
}
