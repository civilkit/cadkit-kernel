//! A concave fillet whose round runs past the end of its edge onto a face that is tangent-continuous into a
//! curved wall. The synthetic part: a 3 mm plate (x -30..30, y -30..0, z 0..3) and a rolled wall (a quarter
//! of a cylindrical shell, inner radius 10, outer 13, axis along x through y 0, z 13) that starts at x = 0
//! and rises from the plate's edge y = 0. The picked edge is the 3 mm concave edge x = 0, y = 0 between the
//! plate's side (y = 0, x < 0) and the wall's end (x = 0). The round's footprint (x -r..0, y 0..r) lies over
//! the wall: its material is bounded by the wall's two cylinders carried on along their axis, not by the
//! plate's top and bottom planes (a straight filler 3 mm thick). Expected values are an independent
//! numeric integral of that region.
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_ops::contain::{Containment, Loc};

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

struct M {
    vol: f64,
    body: ck_topo::body::Body,
}

fn run(src: &str, drop_last: bool) -> Result<M, Vec<String>> {
    let mut part = Part::parse(src).unwrap();
    if drop_last {
        part.features.pop();
    }
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    if !r.errors.is_empty() {
        return Err(r.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect());
    }
    let b = ex.0.body.clone().unwrap();
    assert!(ck_topo::check::check(&b, 1e-6).is_empty(), "invalid body: {:?}", ck_topo::check::check(&b, 1e-6));
    Ok(M { vol: ck_topo::mass::mass_props(&b).volume, body: b })
}

fn loc(m: &M, p: [f64; 3]) -> Loc {
    Containment::new(&m.body, 1e-7).classify_point(Vec3::new(p[0], p[1], p[2]), 1e-7)
}

const PART: &str = include_str!("fixtures/tangent_run_on/plate-rolled-wall-fillet.ckpart");
const SLANTED: &str = include_str!("fixtures/tangent_run_on/plate-slanted-side-rolled-wall-fillet.ckpart");
/// The same plate with its side moved back to y = -2.5 for x < 0, so that a 2.5 mm notch face (x = 0, y -2.5..0) runs on
/// coplanar into the wall's end face: the picked edge is x = 0, y = -2.5, and the plate's top and bottom roll into the wall's
/// cylinders along joints 2.5 mm from the edge's ends, inside the round's section.
const SET_BACK: &str = include_str!("fixtures/tangent_run_on/plate-set-back-rolled-wall-fillet.ckpart");
const T: f64 = 3.0;
const RI: f64 = 10.0;

fn with_radius(src: &str, r: f64) -> String {
    src.replace("\"radius\":5", &format!("\"radius\":{r}"))
}

/// Height of the sheet over the point (x, y) of the footprint: the plate's 3 mm for y <= 0, else the wall's height between
/// its two cylinders.
fn height(y: f64) -> f64 {
    if y <= 0.0 {
        T
    } else {
        ((RI + T) * (RI + T) - y * y).sqrt() - (RI * RI - y * y).sqrt()
    }
}

/// x-interval of the triangle `q` on the line at height y (None when the line misses it)
fn tri_span(q: [(f64, f64); 3], y: f64) -> Option<(f64, f64)> {
    let mut xs = vec![];
    for i in 0..3 {
        let (a, b) = (q[i], q[(i + 1) % 3]);
        if (a.1 - y) * (b.1 - y) <= 0.0 && (a.1 - b.1).abs() > 1e-15 {
            xs.push(a.0 + (b.0 - a.0) * (y - a.1) / (b.1 - a.1));
        }
    }
    if xs.is_empty() {
        return None;
    }
    Some((xs.iter().cloned().fold(f64::MAX, f64::min), xs.iter().cloned().fold(f64::MIN, f64::max)))
}

/// Added volume of a round of radius r in the corner at (0, 0) between the plate's side, leaving the corner along `da`
/// (unit, x < 0), and the wall's end (x = 0, along +y): its section (the triangle corner-contact-contact less the ball's
/// disc), integrated over y with the sheet's height there. An independent numeric integral. `y0`: the corner's y (the
/// joint stays at y = 0).
fn expected(r: f64, da: (f64, f64), y0c: f64) -> f64 {
    let db = (0.0, 1.0);
    let th = (da.0 * db.0 + da.1 * db.1).acos();
    let d = r / (0.5 * th).tan();
    let bis = ((da.0 + db.0), (da.1 + db.1));
    let bl = bis.0.hypot(bis.1);
    let k = r / (0.5 * th).sin();
    let c = (bis.0 / bl * k, bis.1 / bl * k);
    let tri = [(0.0, 0.0), (da.0 * d, da.1 * d), (db.0 * d, db.1 * d)];
    let (y0, y1) = (tri.iter().map(|p| p.1).fold(f64::MAX, f64::min), tri.iter().map(|p| p.1).fold(f64::MIN, f64::max));
    let n = 400_000;
    let h = (y1 - y0) / n as f64;
    (0..n)
        .map(|i| {
            let y = y0 + (i as f64 + 0.5) * h;
            let Some((a, b)) = tri_span(tri, y) else { return 0.0 };
            let dy = y - c.1;
            let inside = if dy.abs() < r {
                let half = (r * r - dy * dy).sqrt();
                ((c.0 + half).min(b) - (c.0 - half).max(a)).max(0.0)
            } else {
                0.0
            };
            ((b - a) - inside) * height(y + y0c)
        })
        .sum::<f64>()
        * h
}

fn check(src: &str, r: f64, da: (f64, f64)) {
    check_at(src, r, da, 0.0)
}

fn check_at(src: &str, r: f64, da: (f64, f64), y0c: f64) {
    let a = run(&with_radius(src, r), true).unwrap_or_else(|e| panic!("base failed: {e:?}"));
    let b = run(&with_radius(src, r), false).unwrap_or_else(|e| panic!("fillet r={r} failed: {e:?}"));
    let got = b.vol - a.vol;
    let exp = expected(r, da, y0c);
    eprintln!("r={r}: added {got:.6}, expected {exp:.6}");
    assert!((got - exp).abs() < 1e-4 * exp, "r={r}: added {got}, expected {exp}");
    // over the wall, beside its end face: round material up to the inner cylinder (a straight filler stops at z = 3) and down
    // to the outer one, nothing beyond either
    let y = 0.3 * r;
    let x = -0.02;
    let zi = RI + T - (RI * RI - y * y).sqrt();
    let zo = RI + T - ((RI + T) * (RI + T) - y * y).sqrt();
    assert_eq!(loc(&b, [x, y, zi - 0.01]), Loc::In, "round material up to the inner cylinder");
    assert_eq!(loc(&b, [x, y, zi + 0.01]), Loc::Out, "nothing above the inner cylinder");
    assert_eq!(loc(&b, [x, y, zo + 0.01]), Loc::In, "round material down to the outer cylinder");
    assert_eq!(loc(&b, [x, y, zo - 0.01]), Loc::Out, "nothing below the outer cylinder");
}

const SQUARE: (f64, f64) = (-1.0, 0.0);

#[test]
fn concave_round_follows_the_rolled_wall_r5() {
    // a straight filler (the plate's 3 mm) adds 16.095138; the round over the wall adds 16.232484
    check(PART, 5.0, SQUARE);
}

#[test]
fn concave_round_follows_the_rolled_wall_radii() {
    for r in [2.0, 8.0] {
        check(PART, r, SQUARE);
    }
}

#[test]
fn concave_round_on_a_slanted_side_follows_the_rolled_wall() {
    // the plate's side leaves the corner toward (-30, -10): part of the round lies over the plate (3 mm), part over the wall
    let l = 30f64.hypot(10.0);
    for r in [3.0, 6.0] {
        check(SLANTED, r, (-30.0 / l, -10.0 / l));
    }
}

#[test]
fn concave_round_follows_the_rolled_wall_past_a_set_back_joint() {
    // a straight filler (the plate's 3 mm) adds 16.095138 at r 5; the round that runs on over the wall past the joint adds
    // 16.099005
    for r in [5.0, 8.0] {
        check_at(SET_BACK, r, SQUARE, -2.5);
    }
}
