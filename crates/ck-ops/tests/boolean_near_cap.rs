//! Two cylinders joined end to end whose caps nearly meet (rounded file values): the second starts 1.5e-4 inside the
//! first and is tilted 2.9e-5 rad, so the two caps cross along a line. A bore through the joint, its axis 2e-7 rad off the
//! first cylinder's: the bore wall meets the first cap in a curve that must cross that line. The plane / cylinder section
//! of a nearly square cut was a circle square to the bore's axis, 1e-6 off the cap's plane where the line crosses it, so
//! the crossings were missed and the cut failed (booleanFailed, openEdge on the two caps).
use ck_core::xform::Xform;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::check::check;
use ck_topo::mass::mass_props;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::PI;

/// A circle of radius `r` about the X axis (its seam towards +Y), extruded from x = s0 to x = s1.
fn rod(feature: &str, r: f64, s0: f64, s1: f64) -> Body {
    let f = Frame { o: Vec3::ZERO, x: Vec3::Y, y: Vec3::Z, z: Vec3::X };
    let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::ZERO, r)]);
    extrude(feature, &Profile::new(f, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0, s1, dir: None, draft: 0.0 }).unwrap()
}

/// Volume of the part of a disc of radius `r` (in its plane, y across the tilt) under a plane that is `g` above it at the
/// centre and falls by `tilt` per unit y, clipped at zero: the overlap of the second cylinder's start with the first.
fn wedge(r: f64, g: f64, tilt: f64) -> f64 {
    let n = 200_000;
    let h = 2.0 * r / n as f64;
    (0..n)
        .map(|i| {
            let y = -r + (i as f64 + 0.5) * h;
            2.0 * (r * r - y * y).sqrt() * (g - tilt * y).max(0.0) * h
        })
        .sum()
}

#[test]
fn bore_through_nearly_flush_caps() {
    let (overlap, tilt, bore_tilt) = (1.5e-4, 2.9e-5, 2e-7);
    // the parts turned about Z and moved far from the origin, as a part placed in an assembly
    let place = Xform::translation(Vec3::new(-490.0, 170.0, 0.0)).compose(&Xform::rotation(Vec3::ZERO, Vec3::Z, 1.35));
    let mut body = rod("F1", 28.0, 0.0, 255.0);
    let mut stop = rod("F2", 16.0, 0.0, 15.0);
    stop.transform(&Xform::translation(Vec3::new(255.0 - overlap, 0.0, 0.0)).compose(&Xform::rotation(Vec3::ZERO, Vec3::Z, tilt)));
    let mut bore = rod("F3", 10.5, 30.0, 275.0);
    bore.transform(&Xform::translation(Vec3::new(0.0, 3e-4, 0.0)).compose(&Xform::rotation(Vec3::ZERO, Vec3::Z, bore_tilt)));
    for b in [&mut body, &mut stop, &mut bore] {
        b.transform(&place);
    }
    let joined = boolean(&body, &stop, Op::Union, 1e-6).expect("union");
    assert!(joined.mismatch.is_none() && check(&joined.body, 1e-6).is_empty());
    let r = boolean(&joined.body, &bore, Op::Cut, 1e-6).expect("bore through the joint");
    assert!(r.mismatch.is_none(), "{:?}", r.mismatch);
    assert!(check(&r.body, 1e-6).is_empty(), "{:?}", check(&r.body, 1e-6));
    // body + stop - their overlap, less the bore through both (it ends past the stop) except where they overlap
    let (rb, rs, ro) = (28.0f64, 16.0f64, 10.5f64);
    let want = PI * rb * rb * 255.0 + PI * rs * rs * 15.0 - wedge(rs, overlap, tilt) - (PI * ro * ro * (255.0 - 30.0 + 15.0) - wedge(ro, overlap, tilt));
    let got = mass_props(&r.body).volume;
    assert!((got - want).abs() < 1e-6 * want, "volume {got}, want {want}");
}
