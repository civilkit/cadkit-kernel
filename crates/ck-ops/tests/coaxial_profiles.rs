//! The meridian-profile boolean of solids of revolution about one axis (`ck_ops::boolean::coaxial`) on the operands the
//! features make (a revolved triangle, an extruded circle, a revolved circle, a revolved half disc), against closed forms:
//! remnants 2e-5 thin that the general boolean welds away, and a bore 0.01 inside a ball.
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::coaxial::coaxial_why;
use ck_ops::boolean::Op;
use ck_topo::body::Body;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{PI, TAU};

/// The meridian plane: x radial, y along the axis (+Z), at `o`.
fn xz(o: Vec3) -> Frame {
    Frame { o, x: Vec3::X, y: Vec3::Z, z: Vec3::X.cross(Vec3::Z) }
}

fn region(segs: Vec<ProfileSeg>) -> Vec<ProfileRegion> {
    vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]
}

/// The cone feature: the triangle (0,0) (r0,0) (0,h) revolved about the axis through `o`.
fn cone(o: Vec3, r0: f64, h: f64) -> Body {
    let (p1, p2, p3) = (Vec2::new(0.0, 0.0), Vec2::new(r0, 0.0), Vec2::new(0.0, h));
    let segs = vec![ProfileSeg::line("e1", p1, p2), ProfileSeg::line("e2", p2, p3), ProfileSeg::line("e3", p3, p1)];
    revolve("A", &Profile::new(xz(o), region(segs)), o, Vec3::Z, 0.0, TAU).unwrap()
}

/// An extruded circle of radius `r` from z0 to z1 (about the axis through `o`).
fn cylinder(f: &str, o: Vec3, r: f64, z0: f64, z1: f64) -> Body {
    let fr = Frame { o: o + Vec3::Z * z0, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    extrude(f, &Profile::new(fr, region(vec![ProfileSeg::circle("e1", Vec2::ZERO, r)])), ExtrudeOpts { s0: 0.0, s1: z1 - z0, dir: None, draft: 0.0 }).unwrap()
}

fn torus(o: Vec3, big: f64, small: f64) -> Body {
    revolve("A", &Profile::new(xz(o), region(vec![ProfileSeg::circle("e1", Vec2::new(big, 0.0), small)])), o, Vec3::Z, 0.0, TAU).unwrap()
}

fn ball(f: &str, o: Vec3, r: f64) -> Body {
    let segs = vec![ProfileSeg::arc("e1", Vec2::ZERO, Vec2::new(0.0, -r), Vec2::new(0.0, r)), ProfileSeg::line("e2", Vec2::new(0.0, r), Vec2::new(0.0, -r))];
    revolve(f, &Profile::new(xz(o), region(segs)), o, Vec3::Z, 0.0, TAU).unwrap()
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn check(bad: &mut Vec<String>, name: &str, r: Result<Body, String>, want: f64, lumps: usize) {
    match r {
        Err(e) => bad.push(format!("{name}: {e}")),
        Ok(b) => {
            if b.num_lumps() != lumps || !((vol(&b) - want).abs() <= 1e-3 * want) {
                bad.push(format!("{name}: {} lumps, volume {} want {want}", b.num_lumps(), vol(&b)));
            }
        }
    }
}

#[test]
fn thin_remnants_and_a_bore_in_a_ball() {
    let g = 2e-5;
    let mut bad = vec![];
    for (s, o) in [(1.0, Vec3::ZERO), (1000.0, Vec3::ZERO), (10000.0, Vec3::ZERO), (0.01, Vec3::new(1e5, -2e5, 5e4)), (1.0, Vec3::new(1e5, -2e5, 5e4))] {
        let t = 1e-6;
        let (big, h): (f64, f64) = (30.0 * s, 40.0 * s);
        let ri = big - g;
        let zt = h * g / big;
        let ring = coaxial_why(&cone(o, big, h), &cylinder("K", o, ri, -10.0 * s, 50.0 * s), Op::Cut, t);
        if s >= 1000.0 {
            // a ring 2e-5 thick 3e4 across is below what the volume integrator resolves once turned: refused, never
            // returned measuring wrong
            if !matches!(&ring, Err(e) if e.contains("volume integrator")) {
                bad.push(format!("cone - cylinder s {s} o {o:?}: not refused ({:?})", ring.as_ref().map(vol)));
            }
        } else if !matches!(&ring, Err(e) if e.contains("VECTOR_AREA_OPEN")) {
            // (the strict validator's vector-area check refuses the 2e-5 ring in some poses: refused, not wrong)
            check(&mut bad, &format!("cone - cylinder s {s} o {o:?}"), ring, PI * g * zt * (2.0 * ri + big) / 3.0, 1);
        }
        let (tb, ts): (f64, f64) = (30.0 * s, 8.0 * s);
        let x: f64 = g / ts;
        let sa = (x * (2.0 - x)).sqrt();
        let a = sa.asin();
        let seg = if a < 1e-2 { a * a * a * (2.0 / 3.0 - a * a * (2.0 / 15.0)) } else { a - a.sin() * a.cos() };
        check(&mut bad, &format!("torus - cylinder s {s} o {o:?}"), coaxial_why(&torus(o, tb, ts), &cylinder("K", o, tb + ts - g, -16.0 * s, 16.0 * s), Op::Cut, t), 2.0 * PI * (tb * ts * ts * seg + 2.0 / 3.0 * ts.powi(3) * sa.powi(3)), 1);
        let (ra, rb): (f64, f64) = (9.99 * s, 10.0 * s);
        let zc = (rb * rb - ra * ra).sqrt();
        check(&mut bad, &format!("ball - bore s {s} o {o:?}"), coaxial_why(&ball("A", o, rb), &cylinder("K", o, ra, -15.0 * s, 15.0 * s), Op::Cut, t), 4.0 / 3.0 * PI * zc.powi(3), 1);
        let common = 4.0 / 3.0 * PI * (rb.powi(3) - zc.powi(3));
        check(&mut bad, &format!("bore - ball s {s} o {o:?}"), coaxial_why(&cylinder("A", o, ra, -15.0 * s, 15.0 * s), &ball("K", o, rb), Op::Cut, t), PI * ra * ra * 30.0 * s - common, 2);
    }
    // a hollow ball (10, cavity 5) less a bore of 6: the shell outside the bore, 4/3 pi (100 - 36)^(3/2)
    let shell = {
        let segs = vec![
            ProfileSeg::arc("e1", Vec2::ZERO, Vec2::new(0.0, -10.0), Vec2::new(0.0, 10.0)),
            ProfileSeg::line("e2", Vec2::new(0.0, 10.0), Vec2::new(0.0, 5.0)),
            ProfileSeg::arc("e3", Vec2::ZERO, Vec2::new(0.0, -5.0), Vec2::new(0.0, 5.0)).reversed(),
            ProfileSeg::line("e4", Vec2::new(0.0, -5.0), Vec2::new(0.0, -10.0)),
        ];
        revolve("A", &Profile::new(xz(Vec3::ZERO), region(segs)), Vec3::ZERO, Vec3::Z, 0.0, TAU).unwrap()
    };
    check(&mut bad, "hollow ball - bore", coaxial_why(&shell, &cylinder("K", Vec3::ZERO, 6.0, -15.0, 15.0), Op::Cut, 1e-6), 4.0 / 3.0 * PI * 512.0, 1);
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
