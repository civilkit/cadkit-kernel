//! Torus cut by planes through (or near) its centre, including the bitangent "Villarceau" plane
//! (tilt asin(r/R)): the section is two circles of radius R that cross at the two tangent points.
//! Every case prints a one-line report (`--nocapture`); the assertions are the correctness contract.
use ck_geom::curve::Curve;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::check::check;
use ck_topo::mass::mass_props;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{PI, TAU};

const R: f64 = 10.0;
const RR: f64 = 3.0;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// Torus about the world z axis (profile plane = world XZ).
fn torus() -> Body {
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y };
    let outer = ProfileLoop::new(vec![ProfileSeg::circle("c", v(R, 0.0), RR)]);
    let prof = Profile::new(fr, vec![ProfileRegion { outer, holes: vec![] }]);
    revolve("F1", &prof, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 0.0, TAU).unwrap()
}

/// Half-space block {n.p >= d} as a big slab (n = (0, -sin t, cos t)).
fn slab(tilt: f64, d: f64) -> Body {
    let n = Vec3::new(0.0, -tilt.sin(), tilt.cos());
    let x = Vec3::X;
    let y = n.cross(x);
    let fr = Frame { o: n * d, x, y, z: n };
    let l = 100.0;
    let p = [v(-l, -l), v(l, -l), v(l, l), v(-l, l)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    let prof = Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]);
    extrude("F2", &prof, ExtrudeOpts { s0: 0.0, s1: 50.0, dir: None, draft: 0.0 }).unwrap()
}

/// Volume of torus part with n.p >= d, numeric (polar midpoint rule).
fn upper_volume(tilt: f64, d: f64) -> f64 {
    let (nx, ny, nz) = (0.0, -tilt.sin(), tilt.cos());
    let (nr, np) = (4000, 4000);
    let mut vol = 0.0;
    for i in 0..nr {
        let rho = R - RR + 2.0 * RR * (i as f64 + 0.5) / nr as f64;
        let h = (RR * RR - (rho - R).powi(2)).max(0.0).sqrt();
        for j in 0..np {
            let ph = TAU * (j as f64 + 0.5) / np as f64;
            let (x, y) = (rho * ph.cos(), rho * ph.sin());
            // plane z at (x,y); region z >= zp when nz > 0
            let zp = if nz.abs() < 1e-12 { f64::NAN } else { (d - nx * x - ny * y) / nz };
            let len = if nz.abs() < 1e-12 {
                if nx * x + ny * y >= d { 2.0 * h } else { 0.0 }
            } else if nz > 0.0 {
                (h - zp.clamp(-h, h)).max(0.0)
            } else {
                (zp.clamp(-h, h) + h).max(0.0)
            };
            vol += len * rho * (2.0 * RR / nr as f64) * (TAU / np as f64);
        }
    }
    vol
}

fn kinds(b: &Body) -> String {
    let mut out = vec![];
    for e in b.edge_ids() {
        let c = &b.edge(e).curve;
        let k = match c {
            Curve::Circle { r, .. } => format!("Circle(r={r:.3})"),
            Curve::Line { .. } => "Line".to_string(),
            other => format!("{other:?}").chars().take(14).collect(),
        };
        out.push(k);
    }
    out.join(",")
}

fn circles(b: &Body) -> (usize, usize, Vec<f64>) {
    let (mut n, mut circ, mut radii) = (0, 0, vec![]);
    for e in b.edge_ids() {
        n += 1;
        if let Curve::Circle { r, .. } = &b.edge(e).curve {
            circ += 1;
            radii.push(*r);
        }
    }
    (n, circ, radii)
}

fn case(name: &str, tilt: f64, d: f64, strict: bool) -> bool {
    let (t, s) = (torus(), slab(tilt, d));
    let full = 2.0 * PI * PI * R * RR * RR;
    let up = upper_volume(tilt, d);
    let mut ok = true;
    for (op, label, want) in [(Op::Cut, "cut", full - up), (Op::Intersect, "isect", up)] {
        let r = std::panic::catch_unwind(|| boolean(&t, &s, op, 1e-6));
        match r {
            Err(_) => {
                println!("RESULT {name} {label}: PANIC");
                ok = false;
            }
            Ok(Err(e)) => {
                println!("RESULT {name} {label}: ERR {e}");
                ok = false;
            }
            Ok(Ok(o)) => {
                let issues = check(&o.body, 1e-6);
                let got = mass_props(&o.body).volume;
                let (ne, nc, radii) = circles(&o.body);
                let nf = o.body.face_ids().count();
                println!("KINDS {name} {label}: {}", kinds(&o.body));
                let good = issues.is_empty() && o.mismatch.is_none() && (got - want).abs() < 2e-3 * full;
                println!(
                    "RESULT {name} {label}: valid={} faces={nf} edges={ne} circle_edges={nc} radii={radii:.4?} vol={got:.4} want={want:.4} mismatch={} {}",
                    issues.is_empty(), o.mismatch.is_some(), if good { "OK" } else { "BAD" }
                );
                ok &= good;
            }
        }
    }
    if strict {
        assert!(ok, "{name}");
    }
    ok
}

fn vill() -> f64 {
    (RR / R).asin()
}

#[test]
fn villarceau_exact() {
    assert!(case("villarceau", vill(), 0.0, true));
}
#[test]
fn near_villarceau() {
    let a = case("vill*0.999", vill() * 0.999, 0.0, false);
    let b = case("vill*1.001", vill() * 1.001, 0.0, false);
    assert!(a && b);
}
#[test]
fn controls_through_centre() {
    let mut ok = true;
    for deg in [0.0f64, 30.0, 60.0, 90.0] {
        ok &= case(&format!("tilt{deg}"), deg.to_radians(), 0.0, false);
    }
    assert!(ok);
}
#[test]
fn villarceau_offset() {
    let a = case("vill_off+0.05", vill(), 0.05, false);
    let b = case("vill_off-0.05", vill(), -0.05, false);
    assert!(a && b);
}

/// The bitangent plane gives analytic circles (radius R) and both halves add up to the torus.
#[test]
fn villarceau_exact_circles_and_volumes() {
    let (t, s) = (torus(), slab(vill(), 0.0));
    let full = 2.0 * PI * PI * R * RR * RR;
    let cut = boolean(&t, &s, Op::Cut, 1e-6).unwrap();
    let isect = boolean(&t, &s, Op::Intersect, 1e-6).unwrap();
    for o in [&cut, &isect] {
        assert!(check(&o.body, 1e-6).is_empty());
        assert!(o.mismatch.is_none());
    }
    let (_, nc, radii) = circles(&cut.body);
    assert!(nc >= 2, "section edges must be analytic circles");
    assert!(radii.iter().any(|r| (r - R).abs() < 1e-9), "radii {radii:?}");
    let sum = mass_props(&cut.body).volume + mass_props(&isect.body).volume;
    assert!((sum - full).abs() < 1e-6 * full, "sum {sum} full {full}");
}

/// A tilt 1e-3 rad off the bitangent plane still goes through the general path.
#[test]
fn near_villarceau_general_path() {
    for dt in [1e-3, -1e-3] {
        let (t, s) = (torus(), slab(vill() + dt, 0.0));
        let full = 2.0 * PI * PI * R * RR * RR;
        let cut = boolean(&t, &s, Op::Cut, 1e-6).unwrap();
        let isect = boolean(&t, &s, Op::Intersect, 1e-6).unwrap();
        assert!(check(&cut.body, 1e-6).is_empty() && check(&isect.body, 1e-6).is_empty());
        let sum = mass_props(&cut.body).volume + mass_props(&isect.body).volume;
        assert!((sum - full).abs() < 1e-3 * full, "dt {dt}: sum {sum} full {full}");
    }
}
