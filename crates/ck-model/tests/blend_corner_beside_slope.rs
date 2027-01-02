//! One fillet of the rims of a wedge's faces: the rim of its sloping face runs over the corner rounds along ellipses (free-form
//! rounds), the rims beside it meet in box corners of three picks. The ball leaves a piece of a sphere at such a corner. The
//! free-form builder has no patch for it: where it was given the whole selection, the three rounds ran into each other and
//! met in creases of 60 degrees, 0.22 mm proud of the sphere, with no error and no warning. The rims with the box corners are
//! rounded first: after the sloping rim, a radius of half the corner rounds' and up gave end faces with no mesh, or a body with
//! 17 mm3 too much, with no error either.
//!
//! The expected volumes and areas come from the shape alone. With every edge rounded the part is the wedge moved in by `r` on
//! all its faces and grown again by a ball of `r` (Steiner's formula); the sloping rim alone was integrated over its faces.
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

type Pick = (&'static str, &'static str, [f64; 3]);

fn fillet(id: &str, r: f64, picks: &[Pick]) -> String {
    fillet_on(id, r, picks, true)
}

fn fillet_on(id: &str, r: f64, picks: &[Pick], propagate: bool) -> String {
    let edges: Vec<String> = picks.iter().map(|(a, b, p)| format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}]}}"#, p[0], p[1], p[2])).collect();
    format!(r#"{{"type":"fillet","id":"{id}","radius":{r},"propagate":{propagate},"edges":[{}]}}"#, edges.join(","))
}

/// The wedge (`|x| <= 25`, `y` and `z` from 0 to 40, `y + z <= 43`) with the corners `thin` of its two thin faces rounded by
/// `c`, and then the `fillets`: the errors, and the part.
fn wedge(c: f64, thin: &[Pick], fillets: &[String]) -> (Vec<String>, Body) {
    let pts = [(0, 0), (0, 40), (-3, 40), (-40, 3), (-40, 0)];
    let points: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let lines: Vec<String> = (0..5).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 5)).collect();
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"right"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"mid","depth":50}},{}]}}"#,
        points.join(","),
        lines.join(","),
        std::iter::once(fillet("F3", c, thin)).chain(fillets.iter().cloned()).collect::<Vec<_>>().join(",")
    );
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&Part::parse(&src).unwrap(), &RegenOpts::default(), &mut ex);
    (res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect(), ex.0.body.clone().unwrap())
}

const THIN: [Pick; 4] = [
    ("F2.C1", "F2.S.e3", [25.0, 1.5, 40.0]),
    ("F2.C0", "F2.S.e3", [-25.0, 1.5, 40.0]),
    ("F2.C1", "F2.S.e1", [25.0, 40.0, 1.5]),
    ("F2.C0", "F2.S.e1", [-25.0, 40.0, 1.5]),
];
const SLOPE: [Pick; 2] = [("F2.C1", "F2.S.e2", [25.0, 21.5, 21.5]), ("F2.C0", "F2.S.e2", [-25.0, 21.5, 21.5])];
const OUTER: [Pick; 5] = [
    ("F2.C1", "F2.S.e4", [25.0, 0.0, 18.5]),
    ("F2.C0", "F2.S.e4", [-25.0, 0.0, 18.5]),
    ("F2.C1", "F2.S.e0", [25.0, 18.5, 0.0]),
    ("F2.C0", "F2.S.e0", [-25.0, 18.5, 0.0]),
    ("F2.S.e0", "F2.S.e4", [0.0, 0.0, 0.0]),
];

/// The widest angle (degrees) between the two faces' normals along the edges that `judged` takes, and where.
fn sharpest(b: &Body, judged: &dyn Fn(&[String; 2], ck_geom::Vec3) -> bool) -> (f64, ck_geom::Vec3) {
    let mut worst = (0.0f64, ck_geom::Vec3::ZERO);
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        assert_eq!(fs.len(), 2, "an edge of {} faces", fs.len());
        let ed = b.edge(e);
        if !judged(&[b.face_id_str(fs[0]), b.face_id_str(fs[1])], b.edge_mid(e)) {
            continue;
        }
        for i in 0..=16 {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 16.0);
            let normal = |f| {
                let (u, v, _) = b.face(f).surface.closest_point(p);
                b.outward_normal(f, u, v).normalize()
            };
            let turn = normal(fs[0]).dot(normal(fs[1])).clamp(-1.0, 1.0).acos().to_degrees();
            if turn > worst.0 {
                worst = (turn, p);
            }
        }
    }
    worst
}

/// Volume and area of the wedge, its thin corners rounded by `c0`, with every edge rounded by `r` (less than `c0`, and up to
/// 2.1: wider, the rounds along the thin faces meet).
fn all_rounded(c0: f64, r: f64) -> (f64, f64) {
    use std::f64::consts::{FRAC_PI_2, PI, SQRT_2};
    let simpson = |f: &dyn Fn(f64) -> f64| {
        let (n, h) = (2000, FRAC_PI_2 / 2000.0);
        (0..=n).map(|i| f(i as f64 * h) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
    };
    // the wedge moved in by r: |x| <= hx, y and z from r to top, y + z <= k, the thin corners rounded by c about z = mid
    let (c, hx, top, k) = (c0 - r, 25.0 - r, 40.0 - r, 43.0 - SQRT_2 * r);
    let (side, thin, mid) = (top - r, k - top - r, top - c);
    let volume = (side * side - (side - thin).powi(2) / 2.0) * 2.0 * hx - 4.0 * simpson(&|t| (c - c * t.sin()) * (k - mid - c * t.cos() - r) * c * t.sin());
    let walls = simpson(&|t| (k - mid - c * t.cos() - r) * c);
    let corner = c * c * (1.0 - PI / 4.0);
    let area = 2.0 * ((mid - r).powi(2) - (2.0 * mid - k).powi(2) / 2.0)
        + 4.0 * (hx - c) * thin
        + 2.0 * (2.0 * hx * side - 2.0 * corner)
        + 4.0 * SQRT_2 * (hx * (mid - k / 2.0) + (hx - c) * c + PI * c * c / 4.0)
        + 4.0 * walls;
    // half the sum of each edge's length times the angle its faces turn by, and the corner walls' own bend
    let bend = 0.5 * FRAC_PI_2 * (2.0 * hx + 4.0 * (mid - r) + 4.0 * FRAC_PI_2 * c + 4.0 * (hx - c) + 2.0 * SQRT_2 * (2.0 * mid - k))
        + 0.5 * PI / 4.0 * 4.0 * (hx - c)
        + 2.0 * simpson(&|t| c * (1.0 + t.sin().powi(2)).sqrt() * (t.cos() / SQRT_2).acos())
        + 4.0 * walls / (2.0 * c);
    (volume + area * r + bend * r * r + 4.0 / 3.0 * PI * r.powi(3), area + 2.0 * bend * r + 4.0 * PI * r * r)
}

fn measure(b: &Body) -> (f64, f64) {
    (ck_topo::mass::body_volume(b), ck_topo::mass::surface_area(b))
}

#[test]
fn the_sloping_rim_alone_is_the_balls_round() {
    let (errs, b) = wedge(3.0, &THIN, &[fillet("F4", 1.0, &SLOPE)]);
    assert!(errs.is_empty(), "{errs:?}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
    let (v, a) = measure(&b);
    assert!((v - 45723.786202991).abs() < 1e-3 && (a - 8669.959065340).abs() < 1e-3, "volume {v}, area {a}");
    let (turn, at) = sharpest(&b, &|f, _| f.iter().any(|x| x.starts_with("F4.")));
    assert!(turn < 0.5, "{turn} degrees at {at:?}");
}

#[test]
fn every_rim_in_one_fillet_has_the_balls_corners() {
    let (v, a) = all_rounded(3.0, 1.0);
    assert!((v - 45659.000922529).abs() < 1e-6 && (a - 8538.388504416).abs() < 1e-6, "the formula: {v}, {a}");
    let forward: Vec<Pick> = OUTER.iter().chain(&SLOPE).copied().collect();
    let backward: Vec<Pick> = forward.iter().rev().copied().collect();
    let mut wrong = vec![];
    // (the thin faces are 3 wide: up to r 0.6 the rims were always built apart)
    for (r, picks) in [(0.5, &forward), (0.7, &backward), (1.0, &forward), (1.0, &backward), (1.5, &forward), (2.0, &backward)] {
        wrong.extend(off_the_ball(3.0, r, picks, true, (2e-3 * r, 0.5)));
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// What is wrong with the wedge, its thin corners rounded by `c`, after one fillet of `r` that rounds every edge: errors, the
/// volume and area against the exact ones, an open mesh (a face with no mesh is a hole on the screen and in an STL), creases.
/// `most`: how far the volume may be off (mm3), and the widest angle (degrees) between two faces at an edge.
fn off_the_ball(c: f64, r: f64, picks: &[Pick], propagate: bool, most: (f64, f64)) -> Option<String> {
    let at = format!("corners {c}, r {r}, {} picks from {:?}", picks.len(), picks[0].2);
    let (errs, b) = wedge(c, &THIN, &[fillet_on("F4", r, picks, propagate)]);
    if !errs.is_empty() {
        return Some(format!("{at}: {errs:?}"));
    }
    let (want, got) = (all_rounded(c, r), measure(&b));
    let (turn, p) = sharpest(&b, &|_, _| true);
    let m = ck_tess::mesh::tessellate(&b).mesh;
    let mut issues: Vec<String> = ck_check::validate(&b, 1e-6).iter().map(|i| format!("{} {}", i.code, i.entity)).collect();
    issues.extend(ck_check::tessellation::check_mesh_why(&b, &m.positions, &m.tri_face, &m.failed, &m.failed_why).iter().map(|i| format!("{} {}", i.code, i.entity)));
    println!("{at}: volume off {:.6}, area off {:.6}, {} faces, sharpest {turn:.4} at {p:?}, {issues:?}", got.0 - want.0, got.1 - want.1, b.face_ids().count());
    (!issues.is_empty() || (got.0 - want.0).abs() > most.0 || (got.1 - want.1).abs() > 2e-3 * r || turn > most.1)
        .then(|| format!("{at}: volume {} for {}, area {} for {}, {turn} degrees at {p:?}, {issues:?}", got.0, want.0, got.1, want.1))
}

/// Radii below, at and above half the corner rounds' radius, by the seven picks that propagate along every rim and by all
/// nineteen edges one by one in three orders. (Where the sloping rim's round starts depends on the order of the picks; begun at
/// some edges it is up to 0.037 mm3 off with a slight kink at a joint, and it is so for that rim alone.)
#[test]
fn a_round_of_half_the_corner_rounds_and_more_has_no_hole() {
    let rims: Vec<Pick> = OUTER.iter().chain(&SLOPE).copied().collect();
    let mut wrong = vec![];
    for (c, r) in [(2.0, 0.5), (2.0, 1.0), (2.0, 1.2), (3.0, 1.0), (3.0, 1.5), (3.0, 2.0), (4.0, 1.0), (4.0, 1.5), (4.0, 2.0)] {
        let m = c * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
        let (x, t) = (25.0 - m, 40.0 - m);
        let every: Vec<Pick> = rims
            .iter()
            .copied()
            .chain([
                ("F2.S.e4", "F3.B0", [x, 0.0, t]),
                ("F2.S.e4", "F3.B1", [-x, 0.0, t]),
                ("F2.S.e0", "F3.B2", [x, t, 0.0]),
                ("F2.S.e0", "F3.B3", [-x, t, 0.0]),
                ("F2.S.e3", "F2.S.e4", [0.0, 0.0, 40.0]),
                ("F2.S.e0", "F2.S.e1", [0.0, 40.0, 0.0]),
                ("F2.S.e2", "F2.S.e3", [0.0, 3.0, 40.0]),
                ("F2.S.e1", "F2.S.e2", [0.0, 40.0, 3.0]),
                ("F2.S.e2", "F3.B0", [x, 3.0 + m, t]),
                ("F2.S.e2", "F3.B1", [-x, 3.0 + m, t]),
                ("F2.S.e2", "F3.B2", [x, t, 3.0 + m]),
                ("F2.S.e2", "F3.B3", [-x, t, 3.0 + m]),
            ])
            .collect();
        let reversed: Vec<Pick> = every.iter().rev().copied().collect();
        // (7 and 19 have no common factor: every pick once)
        let mixed: Vec<Pick> = (0..every.len()).map(|i| every[(i * 7 + 3) % every.len()]).collect();
        wrong.extend(off_the_ball(c, r, &rims, true, (2e-3 * r, 0.5)));
        for picks in [&every, &reversed, &mixed] {
            wrong.extend(off_the_ball(c, r, picks, false, (0.04, 1.0)));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The smallest part that showed it: one thin corner rounded, and one box corner.
#[test]
fn one_corner_beside_the_sloping_rim() {
    let corner = [OUTER[0], ("F2.C1", "F2.S.e0", [25.0, 20.0, 0.0]), OUTER[4], ("F2.C1", "F2.S.e2", [25.0, 23.0, 20.0])];
    let (errs, b) = wedge(3.0, &THIN[..1], &[fillet("F4", 1.0, &corner)]);
    assert!(errs.is_empty(), "{errs:?}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
    let (v, _) = measure(&b);
    // (the sloping rim's round stops 0.0025 mm3 short at its open end, alone too; the creased corner was 0.061 over)
    assert!((v - 45717.886830423).abs() < 4e-3, "volume {v}");
    let (turn, at) = sharpest(&b, &|f, _| f.iter().all(|x| x.starts_with("F4.B") || x.starts_with("F4.V") || x.starts_with("F3.")));
    assert!(turn < 0.5, "{turn} degrees at {at:?}");
}

/// A corner of three picks that the sloping rim itself runs into: a smooth corner or a refusal, never creases.
#[test]
fn a_corner_on_the_sloping_rim_is_smooth_or_refused() {
    let picks = [("F2.C1", "F2.S.e2", [25.0, 23.0, 20.0]), THIN[1], SLOPE[1]];
    let (errs, b) = wedge(3.0, &THIN[..1], &[fillet("F4", 1.0, &picks)]);
    println!("{errs:?}");
    if errs.is_empty() {
        let (turn, at) = sharpest(&b, &|f, p| f.iter().all(|x| x.starts_with("F4.")) && p.dist(ck_geom::Vec3::new(-25.0, 3.0, 40.0)) < 4.0);
        assert!(turn < 0.5, "{turn} degrees at {at:?}");
    } else {
        assert!(errs[0].contains("F4") && errs[0].contains("branching blend selection"), "{errs:?}");
    }
}
