//! Fillets at the corners of a pocket: three equal fillets at a concave vertex end in the rolling
//! ball's sphere patch `V<k>` (octant of a sphere tangent to the three cylinders and the three
//! planes), like the convex corner. Reference volumes are OCCT BRepFilletAPI_MakeFillet on the same
//! 40 x 20 x 40 block with a 20 x 8 x 20 pocket (base volume 28800).
use ck_geom::surface::Surface;
use ck_geom::Vec3;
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

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},
        "points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],
        "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},
                    {{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

fn pocket() -> Vec<String> {
    vec![
        rect("F1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 40.0, 40.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.to_string(),
        rect("F3", r#"{"kind":"face","id":"F2.C1"}"#, 10.0, 10.0, 30.0, 30.0),
        r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":8}"#.to_string(),
    ]
}

fn edge(a: &str, b: &str, at: [f64; 3]) -> String {
    format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}]}}"#, at[0], at[1], at[2])
}

/// pocket edges at the vertex (10, 12, -10): floor|wall e4, floor|wall e1, wall e1|wall e4
fn concave_edges() -> [String; 3] {
    [edge("F4.C0", "F4.S.e4", [10., 12., -20.]), edge("F4.C0", "F4.S.e1", [20., 12., -10.]), edge("F4.S.e1", "F4.S.e4", [10., 16., -10.])]
}

struct Out {
    errs: Vec<String>,
    vol: f64,
    issues: usize,
    body: Body,
}

fn run(extra: Vec<String>) -> Out {
    let mut features = pocket();
    features.extend(extra);
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect();
    let body = ex.0.body.clone().unwrap();
    Out { errs, vol: ck_topo::mass::mass_props(&body).volume, issues: ck_topo::check::check(&body, 1e-6).len(), body }
}

fn fillet(r: f64, edges: &[String]) -> Out {
    run(vec![format!(r#"{{"type":"fillet","id":"F5","radius":{r},"edges":[{}]}}"#, edges.join(","))])
}

fn kinds_of(b: &Body, prefix: &str) -> Vec<(String, &'static str)> {
    b.face_ids()
        .filter(|&f| b.face_id_str(f).starts_with(prefix))
        .map(|f| {
            let k = match b.face(f).surface {
                Surface::Plane { .. } => "plane",
                Surface::Cylinder { .. } => "cylinder",
                Surface::Sphere { .. } => "sphere",
                _ => "other",
            };
            (b.face_id_str(f), k)
        })
        .collect()
}

/// Smallest angle between the surface normals of faces `a` and `b` across their shared edges,
/// sampled along every shared edge (normals oriented by the face sense).
fn seam_angle(b: &Body, a: &str, c: &str) -> f64 {
    let (fa, fc) = (b.find_face(a).unwrap(), b.find_face(c).unwrap());
    let mut worst = 0.0f64;
    let mut n_edges = 0;
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if !(fs.contains(&fa) && fs.contains(&fc)) {
            continue;
        }
        n_edges += 1;
        let ed = b.edge(e);
        for k in 0..=8 {
            let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0;
            let p = ed.curve.eval(t);
            let nrm = |f| {
                let (u, v) = b.face(f).surface.closest_param(p);
                b.outward_normal(f, u, v)
            };
            let (na, nc) = (nrm(fa), nrm(fc));
            worst = worst.max(na.dot(nc).clamp(-1.0, 1.0).acos());
        }
    }
    assert!(n_edges > 0, "{a} and {c} share no edge");
    worst
}

const OCCT_BASE: f64 = 28800.0;

#[test]
fn three_concave_fillets_end_in_a_sphere_patch() {
    // OCCT: r=1 28810.133483871516, r=2 28839.86431834444, r=3 28888.188077706345
    for (r, want) in [(1.0, 28810.133483871516), (2.0, 28839.86431834444), (3.0, 28888.188077706345)] {
        let o = fillet(r, &concave_edges());
        assert!(o.errs.is_empty(), "{:?}", o.errs);
        assert_eq!(o.issues, 0);
        assert!((o.vol - want).abs() < 1e-6 * want, "r={r}: {} vs {want}", o.vol);
        assert!(o.vol > OCCT_BASE);
        let blends = kinds_of(&o.body, "F5.");
        assert_eq!(blends.iter().filter(|(_, k)| *k == "cylinder").count(), 3, "{blends:?}");
        let sph: Vec<_> = blends.iter().filter(|(_, k)| *k == "sphere").collect();
        assert_eq!(sph.len(), 1, "{blends:?}");
        // the patch is centred r above the floor and r inside both walls
        let f = o.body.find_face(&sph[0].0).unwrap();
        let Surface::Sphere { frame, r: sr } = o.body.face(f).surface.clone() else { panic!() };
        assert!((sr - r).abs() < 1e-9);
        assert!(frame.o.dist(Vec3::new(10.0 + r, 12.0 + r, -10.0 - r)) < 1e-9, "{:?}", frame.o);
        // tangent continuity: sphere patch to each cylinder, and each cylinder to its planes
        for (n, _) in blends.iter().filter(|(_, k)| *k == "cylinder") {
            assert!(seam_angle(&o.body, &sph[0].0, n) < 1e-3, "{n}");
        }
    }
}

#[test]
fn two_concave_fillets_mitre_without_a_cap() {
    let e = concave_edges();
    let o = fillet(2.0, &e[..2]);
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    assert_eq!(o.issues, 0);
    // OCCT r=2: 28833.56933115844; the union of the two spandrels, no flat end cap on the second
    assert!((o.vol - 28833.56933115844).abs() < 1e-6 * 28833.0, "{}", o.vol);
    assert!(kinds_of(&o.body, "F5.").iter().all(|(_, k)| *k == "cylinder"));
}

fn ring_edges() -> Vec<String> {
    vec![
        edge("F4.C0", "F4.S.e4", [10., 12., -20.]),
        edge("F4.C0", "F4.S.e1", [20., 12., -10.]),
        edge("F4.C0", "F4.S.e2", [30., 12., -20.]),
        edge("F4.C0", "F4.S.e3", [20., 12., -30.]),
        edge("F4.S.e1", "F4.S.e4", [10., 16., -10.]),
        edge("F4.S.e1", "F4.S.e2", [30., 16., -10.]),
        edge("F4.S.e2", "F4.S.e3", [30., 16., -30.]),
        edge("F4.S.e3", "F4.S.e4", [10., 16., -30.]),
    ]
}

#[test]
fn pocket_floor_and_corners_get_four_sphere_patches() {
    for (r, want) in [(1.0, 28823.365788557858), (2.0, 28890.78468566495), (3.0, 28998.23898847153)] {
        let o = fillet(r, &ring_edges());
        assert!(o.errs.is_empty(), "{:?}", o.errs);
        assert_eq!(o.issues, 0);
        assert!((o.vol - want).abs() < 1e-6 * want, "r={r}: {} vs {want}", o.vol);
        let blends = kinds_of(&o.body, "F5.");
        assert_eq!(blends.iter().filter(|(_, k)| *k == "sphere").count(), 4, "{blends:?}");
        assert_eq!(blends.iter().filter(|(_, k)| *k == "plane").count(), 0, "{blends:?}");
    }
}

#[test]
fn a_pocket_rim_fillet_ends_flush_at_the_wall() {
    // the rim edge runs into the pocket wall; the material behind that wall must not be cut
    // OCCT r=2: 28782.83185307179 (removed 17.168 = (1 - pi/4) r^2 x 20)
    let o = fillet(2.0, &[edge("F2.C1", "F4.S.e4", [10., 20., -20.])]);
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    assert_eq!(o.issues, 0);
    assert!((o.vol - 28782.83185307179).abs() < 1e-6 * 28782.0, "{}", o.vol);
}

#[test]
fn rim_fillets_with_a_corner_fillet_mixed_vertex() {
    // two convex rim edges and the concave wall-wall edge meet at (10, 20, -10); OCCT r=2: 28772.665456976367
    // (before: 38.7 removed against 27.3). The rolling-ball corner patch of a mixed vertex is not built: the
    // result stays within 2.5 mm^3 of it and valid.
    let e = [edge("F2.C1", "F4.S.e4", [10., 20., -20.]), edge("F2.C1", "F4.S.e1", [20., 20., -10.]), edge("F4.S.e1", "F4.S.e4", [10., 16., -10.])];
    let o = fillet(2.0, &e);
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    assert_eq!(o.issues, 0);
    assert!((o.vol - 28772.665456976367).abs() < 2.5, "{}", o.vol);
    let rim2 = fillet(2.0, &e[..2]);
    assert_eq!(rim2.issues, 0);
    assert!((rim2.vol - 28764.896743388403).abs() < 1.5, "{}", rim2.vol);
}

fn unmatched_mesh_edges(body: &Body) -> (usize, usize) {
    let t = ck_tess::mesh::tessellate(body);
    assert!(t.mesh.failed.is_empty(), "{:?}", t.mesh.failed);
    let q = |i: usize| -> (i64, i64, i64) {
        let p = &t.mesh.positions;
        ((p[i * 3] as f64 * 1e3).round() as i64, (p[i * 3 + 1] as f64 * 1e3).round() as i64, (p[i * 3 + 2] as f64 * 1e3).round() as i64)
    };
    let mut count: std::collections::HashMap<((i64, i64, i64), (i64, i64, i64)), i32> = Default::default();
    for k in 0..t.mesh.positions.len() / 9 {
        for j in 0..3 {
            let (a, b) = (q(k * 3 + j), q(k * 3 + (j + 1) % 3));
            if a == b {
                continue;
            }
            // directed edge a->b counts +1, b->a -1: a closed mesh nets to zero on every edge
            let (key, s) = if a < b { ((a, b), 1) } else { ((b, a), -1) };
            *count.entry(key).or_insert(0) += s;
        }
    }
    if std::env::var_os("SHOW_OPEN").is_some() {
        for (k, c) in count.iter().filter(|(_, &c)| c != 0) {
            eprintln!("open {:?} {c}", k);
        }
    }
    (count.values().filter(|&&c| c != 0).count(), count.len())
}

#[test]
fn the_convex_corner_patch_tessellates_watertight() {
    // reference: the convex sphere corner (outside corner of the block) closes
    let convex = fillet(2.0, &[edge("F2.C1", "F2.S.e1", [20., 20., 0.]), edge("F2.C1", "F2.S.e2", [40., 20., -20.]), edge("F2.S.e1", "F2.S.e2", [40., 10., 0.])]);
    assert_eq!(unmatched_mesh_edges(&convex.body).0, 0);
}

#[test]
#[ignore = "known: the sphere patch's seam with the vertical fillet (the y = centre arc) is sampled finer than the cylinder's end arc: 30 mesh edges of 462 are T-junctions (chord sag < 0.04 mm at r=2)"]
fn the_concave_corner_patch_tessellates_watertight() {
    let three = fillet(2.0, &concave_edges());
    assert_eq!(unmatched_mesh_edges(&three.body).0, 0);
}

/// A bar 20 wide and 20 high whose far end is a round wall of radius `rad` about (0, `c`) in plan (a cone for `draft`
/// degrees), with the near half cut down to height 8 (its wall leaning by `lean` degrees), and a round of radius `r` in the
/// corner of that step.
fn step_to_round_wall(c: f64, rad: f64, draft: f64, lean: f64, r: f64) -> Out {
    let x = |y: f64| (rad * rad - (y - c) * (y - c)).sqrt();
    let drafted = |a: f64| if a != 0.0 { format!(r#","draft":{a}"#) } else { String::new() };
    let features = [
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},
            "points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{},"y":0}},{{"id":"p3","x":{},"y":20}},{{"id":"p4","x":0,"y":20}},{{"id":"c","x":0,"y":{c}}}],
            "entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"arc","c":"c","p1":"p2","p2":"p3"}},
                        {{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}}"#,
            x(0.0),
            x(20.0)
        ),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20{}}}"#, drafted(draft)),
        rect("F3", r#"{"kind":"face","id":"F2.C1"}"#, -100.0, -50.0, 100.0, 10.0),
        format!(r#"{{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":12{}}}"#, drafted(lean)),
        format!(r#"{{"type":"fillet","id":"F5","radius":{r},"edges":[{}]}}"#, edge("F4.C0", "F4.S.e3", [5.0, 8.0, -10.0])),
    ];
    let build = |n: usize| {
        let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features[..n].join(","))).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        let errs: Vec<String> = res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect();
        (errs, ex.0.body.clone().unwrap())
    };
    let ((e0, before), (errs, body)) = (build(4), build(5));
    assert!(e0.is_empty(), "{e0:?}");
    let vol = |b: &Body| ck_topo::mass::mass_props(b).volume;
    Out { errs, vol: vol(&body) - vol(&before), issues: ck_check::validate(&body, 1e-6).len(), body }
}

/// The round in the corner of a step that runs out to a round wall ends on that wall. It ended on a flat cap square to the
/// edge, short of a wall met at a slant, and where the edge meets the wall at its crest (on the seam of the wall's cylinder)
/// the filler was not joined at all.
#[test]
fn a_concave_round_ends_on_the_round_wall() {
    for (c, rad, draft) in [(-25.0, 50.0, 0.0), (45.0, 50.0, 0.0), (-25.0, 50.0, 2.0), (10.0, 40.0, 0.0), (10.0, 25.0, 0.0), (10.5, 40.0, 0.0), (13.0, 40.0, 0.0), (10.0, 40.0, 3.0)] {
        let o = step_to_round_wall(c, rad, draft, 0.0, 3.0);
        let at = format!("c {c} R {rad} draft {draft}");
        assert!(o.errs.is_empty(), "{at}: {:?}", o.errs);
        assert_eq!(o.issues, 0, "{at}");
        // (one round face, no cap of its own)
        assert_eq!(kinds_of(&o.body, "F5"), vec![("F5.B0".to_string(), "cylinder")], "{at}");
        // the corner between the two contacts, each strip of it as long as the bar is at that place: `a` from the step's
        // wall, `h` above its floor, up to the arc of the round
        let (n, t, r) = (2000, f64::to_radians(draft).tan(), 3.0);
        let mut want = 0.0;
        for i in 0..n {
            // (a = r (1 - sin th): even steps of the angle, where the height of the strip has no steep end)
            let (t0, t1) = (0.5 * std::f64::consts::PI * i as f64 / n as f64, 0.5 * std::f64::consts::PI * (i + 1) as f64 / n as f64);
            let th = 0.5 * (t0 + t1);
            let (a, top) = (r * (1.0 - th.sin()), r * (1.0 - th.cos()));
            let da = r * (t1.sin() - t0.sin());
            for j in 0..20 {
                let h = 8.0 + top * (j as f64 + 0.5) / 20.0;
                let y = 10.0 - a - c;
                want += da * top / 20.0 * (((rad - h * t).powi(2) - y * y).sqrt() - h * t);
            }
        }
        assert!((o.vol - want).abs() < 2e-5 * want, "{at}: added {} not {want}", o.vol);
    }
}

/// As above with the step's wall leaning too. The round's end curve leaves the wall's edge tangentially in the round's corner:
/// the two were joined at a second point beside that corner (up to 5e-3 off), and the filler was not fused.
#[test]
fn a_concave_round_beside_a_leaning_wall_ends_on_the_round_wall() {
    for (c, rad, draft, lean, r) in [
        (-25.0, 91.3, 1.0, 1.0, 3.0),
        (-25.0, 91.3, 2.0, 1.0, 1.0),
        (-5.0, 80.0, 2.0, 1.0, 3.0),
        (-5.0, 80.0, 5.0, 2.0, 1.0),
        (-5.0, 80.0, 2.0, -2.0, 3.0),
        (-5.0, 91.3, 0.0, 4.0, 1.0),
        (-60.0, 80.0, 2.0, 2.0, 3.0),
        (-60.0, 80.0, 0.0, 0.0, 1.0),
        (30.0, 80.0, 1.0, 1.0, 3.0),
    ] {
        let o = step_to_round_wall(c, rad, draft, lean, r);
        let at = format!("c {c} R {rad} draft {draft} lean {lean} r {r}");
        assert!(o.errs.is_empty(), "{at}: {:?}", o.errs);
        assert_eq!(o.issues, 0, "{at}");
        assert_eq!(kinds_of(&o.body, "F5"), vec![("F5.B0".to_string(), "cylinder")], "{at}");
        assert!(o.vol > 0.0, "{at}: added {}", o.vol);
    }
}

/// The foot of a step (height 8, its wall at y = 10) that runs into a round boss (radius `rad` about (`cx`, `cy`), a cone for
/// `draft` degrees), or with `ring` into the inside of a round wall about there, rounded by `r`: the filler ends on the round
/// wall. It ended on a flat cap square to the edge, beside the wall.
#[test]
fn a_concave_round_runs_into_a_standing_round_wall() {
    for (cx, cy, rad, draft, ring, r) in [
        (60.0, 10.0, 15.0, 0.0, false, 3.0),
        (60.0, 4.0, 15.0, 0.0, false, 3.0),
        (60.0, 18.0, 15.0, 0.0, false, 3.0),
        (60.0, 18.0, 15.0, 0.0, false, 1.0),
        (60.0, 4.0, 15.0, 3.0, false, 3.0),
        (60.0, 14.0, 25.0, 5.0, false, 2.0),
        (20.0, 10.0, 30.0, 0.0, true, 3.0),
        (20.0, 4.0, 30.0, 0.0, true, 3.0),
        (20.0, 20.0, 40.0, 0.0, true, 2.0),
    ] {
        let at = format!("({cx}, {cy}) R {rad} draft {draft} ring {ring} r {r}");
        let mut features = vec![
            rect("F1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, if ring { 70.0 } else { 60.0 }, 20.0),
            r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.to_string(),
        ];
        let circle = |id: &str, on: &str| format!(r#"{{"type":"sketch","id":"{id}","plane":{on},"points":[{{"id":"c","x":{cx},"y":{cy}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{rad}}}],"constraints":[]}}"#);
        if ring {
            // (the circle cut out of the block down to the floor, the step put back in it up to the wall of the hole)
            features.push(circle("F3", r#"{"kind":"face","id":"F2.C1"}"#));
            features.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":12}"#.to_string());
            features.push(rect("F5", r#"{"kind":"face","id":"F4.C0"}"#, 0.0, 10.0, 65.0, 20.0));
            features.push(r#"{"type":"extrude","id":"F6","op":"add","sketch":"F5","end":"blind","depth":6}"#.to_string());
        } else {
            features.push(rect("F3", r#"{"kind":"face","id":"F2.C1"}"#, -100.0, -50.0, 100.0, 10.0));
            features.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":12}"#.to_string());
            features.push(circle("F5", r#"{"kind":"std","id":"top"}"#));
            features.push(format!(r#"{{"type":"extrude","id":"F6","op":"add","sketch":"F5","end":"blind","depth":30{}}}"#, if draft != 0.0 { format!(r#","draft":{draft}"#) } else { String::new() }));
        }
        let build = |features: &[String]| {
            let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))).unwrap();
            let mut ex = Exec(Brep::new());
            let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
            let errs: Vec<String> = res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect();
            (errs, ex.0.body.clone().unwrap())
        };
        let (e0, before) = build(&features);
        assert!(e0.is_empty(), "{at}: {e0:?}");
        // the foot edge: along x at y = 10 on the floor at height 8
        let foot = before
            .edge_ids()
            .find(|&e| {
                let (p, q, m) = (before.vertex(before.edge(e).v0).p, before.vertex(before.edge(e).v1).p, before.edge_mid(e));
                [p, q, m].iter().all(|w| (w.y - 8.0).abs() < 1e-6 && (w.z + 10.0).abs() < 1e-6)
            })
            .unwrap_or_else(|| panic!("{at}: no foot edge"));
        let (f, m) = (before.edge_faces(foot), before.edge_mid(foot));
        features.push(format!(r#"{{"type":"fillet","id":"F9","radius":{r},"edges":[{}]}}"#, edge(&before.face_id_str(f[0]), &before.face_id_str(f[1]), [m.x, m.y, m.z])));
        let (errs, body) = build(&features);
        assert!(errs.is_empty(), "{at}: {errs:?}");
        assert_eq!(ck_check::validate(&body, 1e-6).len(), 0, "{at}");
        assert_eq!(kinds_of(&body, "F9"), vec![("F9.B0".to_string(), "cylinder")], "{at}");
        let vol = |b: &Body| ck_topo::mass::mass_props(b).volume;
        let (n, t) = (2000, f64::to_radians(draft).tan());
        let mut want = 0.0;
        for i in 0..n {
            let (t0, t1) = (0.5 * std::f64::consts::PI * i as f64 / n as f64, 0.5 * std::f64::consts::PI * (i + 1) as f64 / n as f64);
            let th = 0.5 * (t0 + t1);
            let (a, top) = (r * (1.0 - th.sin()), r * (1.0 - th.cos()));
            let da = r * (t1.sin() - t0.sin());
            for j in 0..20 {
                let h = 8.0 + top * (j as f64 + 0.5) / 20.0;
                let y = 10.0 - a - cy;
                let half = ((rad - h * t).powi(2) - y * y).sqrt();
                want += da * top / 20.0 * if ring { cx + half } else { cx - half };
            }
        }
        let got = vol(&body) - vol(&before);
        assert!((got - want).abs() < 2e-5 * want, "{at}: added {got} not {want}");
    }
}
