//! Differential sweep of the spline extend's clearance check: the proved rule (`surf_distance::self_clearance`) against
//! the sampled rule it replaced (F2a), on synthetic sheets whose true answer is known in closed form: cylinders and
//! elliptic tubes closing on themselves, helical bands, a closed non-rational tube, and J profiles whose strip runs
//! beside a wall. The proved rule must refuse every strip that overlaps the face and accept every strip that stays a
//! known distance clear; the sampled rule's answers are printed beside it (run with `--nocapture` for the table).

use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;
use ck_ops::patch_solid::patch_sheet;
use ck_ops::surfacing::extend::{extend, set_sampled_clearance, End, Shape};
use ck_topo::body::{Body, EdgeId};

/// A cylinder of radius `r`, height 10, one rational quadratic span per angle of `spans`, stretched by `sx` in x,
/// control point `i` raised by `zoff(i)`.
fn arc_spans(r: f64, sx: f64, spans: &[f64], zoff: &dyn Fn(usize, f64) -> f64) -> BSplineSurface {
    let mut pts = vec![(0.0f64, 1.0f64, 0.0f64)];
    let mut a = 0.0;
    for &th in spans {
        pts.push((a + 0.5 * th, (0.5 * th).cos(), a + 0.5 * th));
        a += th;
        pts.push((a, 1.0, a));
    }
    let n = spans.len();
    let mut knots = vec![0.0; 3];
    for k in 1..n {
        knots.extend([k as f64, k as f64]);
    }
    knots.extend([n as f64; 3]);
    let (mut ctrl, mut ws) = (vec![], vec![]);
    for (i, &(ang, w, at)) in pts.iter().enumerate() {
        for z in [0.0, 10.0] {
            ctrl.push(Vec3::new(sx * r / w * ang.cos(), r / w * ang.sin(), z + zoff(i, at)));
            ws.push(w);
        }
    }
    BSplineSurface::new(2, 1, knots, vec![0., 0., 1., 1.], pts.len(), 2, ctrl, Some(ws)).unwrap()
}

fn edge_near(b: &Body, p: Vec3) -> EdgeId {
    b.edge_ids()
        .min_by(|&x, &y| {
            let m = |e: EdgeId| {
                let ed = b.edge(e);
                ed.curve.eval(0.5 * (ed.t0 + ed.t1)).dist(p)
            };
            m(x).total_cmp(&m(y))
        })
        .unwrap()
}

/// The whole sweep and the sampled rule beside the proved one (`CK_CLEARANCE_DIFF=1`); otherwise a smaller sweep of the
/// proved rule only (the sampled rule is then reported as the proved one's answer, and not counted).
fn full() -> bool {
    std::env::var("CK_CLEARANCE_DIFF").is_ok()
}

/// (accepted by the proved rule, accepted by the sampled rule, milliseconds of the proved run, its refusal)
fn both(sheet: &Body, e: EdgeId, d: f64) -> (bool, bool, f64, String) {
    set_sampled_clearance(false);
    let t0 = std::time::Instant::now();
    let new = extend(sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6);
    let ms = t0.elapsed().as_secs_f64() * 1e3;
    if !full() {
        return (new.is_ok(), new.is_ok(), ms, new.err().map(|e| e.detail.chars().take(60).collect()).unwrap_or_default());
    }
    set_sampled_clearance(true);
    let old = extend(sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6);
    set_sampled_clearance(false);
    let why = match &new {
        Ok(_) => String::new(),
        Err(e) => e.detail.chars().take(60).collect(),
    };
    // a refusal for another reason (a weight breaks down) must be the same under both rules
    if let (Err(a), Err(b)) = (&new, &old) {
        if !a.detail.contains("curls back") && !a.detail.contains("proved clear") {
            assert_eq!(a.detail, b.detail);
        }
    }
    (new.is_ok(), old.is_ok(), ms, why)
}

/// The circle angle (degrees) reached from `from` by the arc length `len` on the ellipse `(sx r cos, r sin)`.
fn ellipse_end(r: f64, sx: f64, from: f64, len: f64) -> f64 {
    let speed = |a: f64| r * (sx * sx * a.sin().powi(2) + a.cos().powi(2)).sqrt();
    let (mut a, mut l, h) = (from.to_radians(), 0.0, 1e-5);
    while l < len {
        l += h * speed(a + 0.5 * h);
        a += h;
    }
    a.to_degrees()
}

#[derive(Default)]
struct Tally {
    rows: Vec<String>,
    /// (truth overlaps, new accepted, old accepted) counts
    overlap: [usize; 3],
    clear: [usize; 3],
}

impl Tally {
    fn add(&mut self, name: String, overlaps: bool, (new, old, ms, why): (bool, bool, f64, String)) {
        let t = if overlaps { &mut self.overlap } else { &mut self.clear };
        t[0] += 1;
        t[1] += new as usize;
        t[2] += old as usize;
        let tag = |ok: bool| if ok { "accept" } else { "refuse" };
        self.rows.push(format!("{name:<44} truth {:<8} proved {:<7} sampled {:<7} {ms:8.1} ms  {why}", if overlaps { "overlap" } else { "clear" }, tag(new), tag(old)));
    }
}

#[test]
fn the_proved_clearance_refuses_every_overlap_and_accepts_known_clear_strips() {
    let mut t = Tally::default();
    // closing cylinders and elliptic tubes
    let (radii, totals): (&[f64], &[f64]) = if full() { (&[1.0, 4.0, 25.0, 300.0], &[350.0, 355.0, 357.0, 358.0, 359.0, 359.5, 360.0]) } else { (&[4.0, 300.0], &[350.0, 357.0, 359.5, 360.0]) };
    for &r in radii {
        for sx in [1.0, 3.0] {
            for &total in totals {
                for extra in [1.0, 2.5, 5.0, 9.0, 10.0, 15.0, 20.0, 40.0] {
                    let s = arc_spans(r, sx, &[f64::to_radians(total / 4.0); 4], &|_, _| 0.0);
                    let sheet = patch_sheet("C", &s, None).unwrap();
                    let e = edge_near(&sheet, s.eval(4.0, 0.5));
                    let end = ellipse_end(r, sx, total, r * f64::to_radians(extra));
                    if (end - 360.0).abs() < 1e-3 {
                        continue;
                    }
                    t.add(format!("tube r {r} x{sx} {total}+{extra}"), end > 360.0, both(&sheet, e, r * f64::to_radians(extra)));
                }
            }
        }
    }
    // helical bands (350 degrees, 10 high): overlapping past 360 while the rise per turn is under the height
    for pitch in [2.0, 6.0, 9.0, 12.0, 20.0] {
        for extra in [5.0, 12.0, 20.0, 30.0] {
            let th = 87.5f64.to_radians();
            let s = arc_spans(4.0, 1.0, &[th; 4], &|_, at| pitch * at / std::f64::consts::TAU);
            let sheet = patch_sheet("H", &s, None).unwrap();
            let e = edge_near(&sheet, s.eval(4.0, 0.5));
            t.add(format!("helix pitch {pitch} 350+{extra}"), 350.0 + extra > 360.0 && pitch < 10.0, both(&sheet, e, 4.0 * f64::to_radians(extra)));
        }
    }
    // a closed non-rational tube: a uniform unclamped cubic loop over 8 points of a wobbly octagon, its two seam edges
    // coincident and not joined; any extension across a seam lies on the face
    {
        let base: Vec<Vec3> = (0..8)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / 8.0;
                let r = 4.0 + if k % 2 == 0 { 0.6 } else { -0.3 };
                Vec3::new(r * a.cos(), r * a.sin(), 0.0)
            })
            .collect();
        let mut ctrl = vec![];
        for k in 0..11 {
            let p = base[k % 8];
            for z in [0.0, 10.0] {
                ctrl.push(Vec3::new(p.x, p.y, z));
            }
        }
        let knots: Vec<f64> = (0..15).map(|k| k as f64).collect();
        let s = BSplineSurface::new(3, 1, knots, vec![0., 0., 1., 1.], 11, 2, ctrl, None).unwrap();
        let sheet = patch_sheet("R", &s, None).unwrap();
        for at in [3.0, 11.0] {
            let e = edge_near(&sheet, s.eval(at, 0.5));
            for d in [0.05, 0.2, 0.5, 1.0, 2.0, 4.0] {
                t.add(format!("closed cubic tube seam u={at} d {d}"), true, both(&sheet, e, d));
            }
        }
    }
    // J profiles: the short leg carried up beside a wall `g` away (the strip never meets it)
    let profile = |cols: &[(f64, f64)]| -> Body {
        let mut ctrl = vec![];
        for &(x, z) in cols {
            for y in [0.0, 10.0] {
                ctrl.push(Vec3::new(x, y, z));
            }
        }
        let n = cols.len();
        let mut knots = vec![0.0, 0.0];
        knots.extend((1..n - 1).map(|k| k as f64));
        knots.extend([(n - 1) as f64; 2]);
        patch_sheet("J", &BSplineSurface::new(1, 1, knots, vec![0., 0., 1., 1.], n, 2, ctrl, None).unwrap(), None).unwrap()
    };
    for g in [1.0, 0.5, 0.2, 0.05] {
        let sheet = profile(&[(0., 2.), (0., 0.), (g, 0.), (g, 10.)]);
        let e = edge_near(&sheet, Vec3::new(0., 5., 2.));
        for d in [0.5, 1.0, 2.0, 4.0, 7.0] {
            t.add(format!("J wall gap {g} d {d}"), false, both(&sheet, e, d));
        }
    }
    // the bowed J (W5): the wall bows in to 0.5 at mid height
    let sheet = profile(&[(0., 2.), (0., 0.), (1., 0.), (0.5, 5.), (1., 10.)]);
    let e = edge_near(&sheet, Vec3::new(0., 5., 2.));
    for d in [1.0, 2.0, 4.0, 7.0] {
        t.add(format!("bowed J d {d}"), false, both(&sheet, e, d));
    }
    // the wall bows in to touch the strip's line at height 5 (d = 3 reaches it)
    let sheet = profile(&[(0., 2.), (0., 0.), (1., 0.), (0., 5.), (1., 10.)]);
    let e = edge_near(&sheet, Vec3::new(0., 5., 2.));
    for d in [1.0, 2.0, 2.9, 3.5, 4.0, 7.0] {
        t.add(format!("touching J d {d}"), d >= 3.0, both(&sheet, e, d));
    }

    for row in &t.rows {
        println!("{row}");
    }
    if !full() {
        println!("(the smaller sweep, proved rule only: set CK_CLEARANCE_DIFF=1 for the whole sweep and the sampled rule)");
    }
    println!(
        "overlap cases {}: proved rule accepted {}, sampled rule accepted {}; clear cases {}: proved rule accepted {}, sampled rule accepted {}",
        t.overlap[0], t.overlap[1], t.overlap[2], t.clear[0], t.clear[1], t.clear[2]
    );
    let bad: Vec<&String> = t.rows.iter().filter(|r| r.contains("truth overlap ") && r.contains("proved accept")).collect();
    assert!(bad.is_empty(), "the proved rule accepted overlaps: {bad:#?}");
    let wrong: Vec<&String> = t.rows.iter().filter(|r| (r.starts_with("J ") || r.starts_with("bowed J")) && r.contains("proved refuse")).collect();
    assert!(wrong.is_empty(), "the proved rule refused strips beside a wall: {wrong:#?}");
}
