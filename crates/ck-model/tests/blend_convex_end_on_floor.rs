//! A convex round whose edge stands on a floor at a slant: the corner edges of a drafted boss, rounded, end on the plate the
//! boss stands on, and the plate goes on past that end. The round must end on the plate's plane. Its tool used to stop flush
//! at the vertex with a cap square to the edge: tilted with the draft, the cap dug into the plate on one side (0.156 deep
//! at r 3 on a 3 degree draft, faces of the tool left in the plate) and stood short of it on the other.
//!
//! Exact value, from the input's geometry alone: each corner round is a prism of the round's section, `r^2 (tan(psi / 2) -
//! psi / 2)` for the walls' normals `psi` apart, along the leaning corner edge, between the plate's plane and the top's
//! (parallel planes): its volume is the section times the height over the cosine of the edge's lean (Cavalieri).
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Out {
    body: Option<Body>,
    errors: Vec<String>,
}

fn run(feats: &[String]) -> Out {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    Out { body: br.body, errors: r.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect() }
}

fn square(id: &str, plane: &str, a: f64, b: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{a},"y":{a}}},{{"id":"p2","x":{b},"y":{a}}},{{"id":"p3","x":{b},"y":{b}}},{{"id":"p4","x":{a},"y":{b}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

/// A 60 x 60 x 10 plate with a boss 20..40 square on it, 15 high, drafted `draft` degrees.
fn boss(draft: f64) -> Vec<String> {
    vec![
        square("F1", r#"{"kind":"std","id":"front"}"#, 0.0, 60.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.into(),
        r#"{"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"front"},"offset":10}"#.into(),
        square("F4", r#"{"kind":"feature","id":"F3"}"#, 20.0, 40.0),
        format!(r#"{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":15,"draft":{draft}}}"#),
    ]
}

/// The boss's four corner edges rounded at `r`.
fn rounded(draft: f64, r: f64) -> Vec<String> {
    let t = draft.to_radians().tan();
    let c = |x: f64, y: f64, a: &str, b: &str| {
        let i = 7.5 * t;
        let (px, py) = (if x > 30.0 { x - i } else { x + i }, if y > 30.0 { y - i } else { y + i });
        format!(r#"{{"faces":["{a}","{b}"],"at":[{px},{py},17.5]}}"#)
    };
    let mut f = boss(draft);
    f.push(format!(
        r#"{{"type":"fillet","id":"F7","radius":{r},"edges":[{},{},{},{}]}}"#,
        c(40.0, 20.0, "F5.S.e1", "F5.S.e2"),
        c(40.0, 40.0, "F5.S.e2", "F5.S.e3"),
        c(20.0, 40.0, "F5.S.e3", "F5.S.e4"),
        c(20.0, 20.0, "F5.S.e4", "F5.S.e1")
    ));
    f
}

fn valid<'a>(o: &'a Out, what: &str) -> &'a Body {
    assert!(o.errors.is_empty(), "{what}: {:?}", o.errors);
    let b = o.body.as_ref().unwrap();
    let issues: Vec<_> = ck_check::validate(b, 1e-6).iter().map(|i| i.code).collect();
    assert!(issues.is_empty(), "{what}: {issues:?}");
    b
}

/// The wall normals of the corner at (40, 20) and the corner edge's direction (up).
fn corner_geometry(draft: f64) -> (Vec3, Vec3, Vec3) {
    let (s, c) = (draft.to_radians().sin(), draft.to_radians().cos());
    let n1 = Vec3::new(0.0, -c, s);
    let n2 = Vec3::new(c, 0.0, s);
    let d = n1.cross(n2).normalize();
    (n1, n2, if d.z < 0.0 { -d } else { d })
}

/// The four corner rounds remove four prisms of the section between the plate's plane and the top's; no face of a tool is
/// left in the plate.
#[test]
fn corner_rounds_of_a_drafted_boss_end_on_the_plate() {
    for (draft, r) in [(3.0, 3.0), (3.0, 1.0), (10.0, 3.0), (20.0, 2.0)] {
        let bare = ck_topo::mass::mass_props(valid(&run(&boss(draft)), "boss")).volume;
        let o = run(&rounded(draft, r));
        let b = valid(&o, &format!("draft {draft} r {r}"));
        let names: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        let lows: Vec<String> = b
            .face_ids()
            .filter(|&f| b.face_edges(f).iter().any(|&e| [b.edge(e).v0, b.edge(e).v1].iter().any(|&v| b.vertex(v).p.z < 10.0 - 1e-6)))
            .map(|f| b.face_id_str(f))
            .filter(|n| n.starts_with("F7"))
            .collect();
        let (n1, n2, d) = corner_geometry(draft);
        let psi = n1.dot(n2).clamp(-1.0, 1.0).acos();
        let area = r * r * ((0.5 * psi).tan() - 0.5 * psi);
        let want = 4.0 * area * 15.0 / d.z;
        let got = bare - ck_topo::mass::mass_props(b).volume;
        eprintln!("draft {draft} r {r}: removed {got:.9}, exact {want:.9} (rel {:.2e}); faces {names:?}", (got - want) / want);
        assert!(lows.is_empty(), "draft {draft} r {r}: faces of the rounds below the plate's top: {lows:?}");
        assert!((got - want).abs() < 1e-7 * want + 1e-9, "draft {draft} r {r}: removed {got}, exact {want}");
    }
}

/// Point by point at the foot of one corner round (draft 10, r 3): the body is the boss less the prism of the section
/// between the plate's plane and the top's, judged on a grid around the foot from the input's faces alone.
#[test]
fn the_foot_of_a_corner_round_is_the_prism_point_by_point() {
    use ck_ops::boolean::classify::{Class, Solid};
    let (draft, r) = (10.0, 3.0);
    let bare = run(&boss(draft));
    let b0 = valid(&bare, "boss");
    let o = run(&rounded(draft, r));
    let b1 = valid(&o, "rounded");
    let (n1, n2, d) = corner_geometry(draft);
    // the corner edge's foot: on the plate (z 10) at the base corner (40, 20)
    let foot = Vec3::new(40.0, 20.0, 10.0);
    // the section's ball centre, r from both walls, inside: `-(n1 + n2) r / (1 + n1 . n2)`, contacts `c + r n`
    let k = -r / (1.0 + n1.dot(n2));
    let centre_off = (n1 + n2) * k;
    let in_prism = |q: Vec3| -> bool {
        // into the section's plane through the foot
        let w = q - foot;
        let h = w.dot(d);
        let p = w - d * h;
        if q.z < 10.0 || q.z > 25.0 {
            return false;
        }
        // inside the wedge (both walls), within the kite (edge, contacts, centre), outside the ball
        if p.dot(n1) > 0.0 || p.dot(n2) > 0.0 {
            return false;
        }
        let c = centre_off;
        let (t1, t2) = (c + n1 * r, c + n2 * r);
        // the kite: the side of the line t1-c and of t2-c that holds the edge point (the origin)
        let side = |a: Vec3, b: Vec3, x: Vec3| (b - a).cross(x - a).dot(d);
        let ok1 = side(t1, c, p) * side(t1, c, Vec3::ZERO) >= 0.0;
        let ok2 = side(c, t2, p) * side(c, t2, Vec3::ZERO) >= 0.0;
        ok1 && ok2 && (p - c).len() >= r
    };
    let (s0, s1) = (Solid::new(b0, 1e-7), Solid::new(b1, 1e-7));
    let (mut n, mut kept, mut over) = (0usize, vec![], vec![]);
    let m = 40;
    for i in 0..m {
        for j in 0..m {
            for kz in 0..m {
                // a box around the foot: 4 mm in from the corner along both walls, 1.5 mm below the plate to 2.5 above
                let q = Vec3::new(36.0 + 4.0 * (i as f64 + 0.5) / m as f64, 20.0 + 4.0 * (j as f64 + 0.5) / m as f64, 8.5 + 4.0 * (kz as f64 + 0.5) / m as f64);
                let model = in_prism(q);
                // (not within 0.01 of where the model changes: the grid judges the inside of each region)
                let near = [Vec3::X, Vec3::Y, Vec3::Z].iter().any(|&a| in_prism(q + a * 0.01) != model || in_prism(q - a * 0.01) != model);
                if near || !matches!(s0.classify(q, Vec3::Z), Class::In) {
                    continue;
                }
                n += 1;
                let gone = !matches!(s1.classify(q, Vec3::Z), Class::In);
                if model && !gone {
                    kept.push(format!("({:.3}, {:.3}, {:.3})", q.x, q.y, q.z));
                }
                if !model && gone {
                    over.push(format!("({:.3}, {:.3}, {:.3})", q.x, q.y, q.z));
                }
            }
        }
    }
    eprintln!("foot grid: {n} points, {} kept inside the prism, {} taken outside it; {:?} {:?}", kept.len(), over.len(), &kept[..kept.len().min(3)], &over[..over.len().min(3)]);
    assert!(n > 20_000, "{n} points");
    assert!(kept.is_empty() && over.is_empty(), "kept {kept:?}, over {over:?}");
}

/// The result check on its own: with the floor cut left out (a test hook), the tool stops flush and its tilted cap digs
/// into the plate, the wrong body this file pins. The check on material past the plane of the face an edge ends on must
/// refuse it, by name, rather than return it.
#[test]
fn the_check_refuses_a_round_that_digs_into_the_floor() {
    for (draft, r) in [(3.0, 3.0), (10.0, 3.0)] {
        ck_ops::blend::set_no_floor_cut(true);
        let o = run(&rounded(draft, r));
        ck_ops::blend::set_no_floor_cut(false);
        assert!(
            o.errors.iter().any(|e| e.starts_with("F7: blendUnsupported") && e.contains("beyond the plane of the face its edge ends on")),
            "draft {draft} r {r}: the dug-in body was not refused: {:?}",
            o.errors
        );
        // and with the cut back, the same model builds
        valid(&run(&rounded(draft, r)), &format!("draft {draft} r {r}"));
    }
}
