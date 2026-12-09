//! Partial revolves whose curved face runs through a pole (a sphere pole or a cone apex): the north and south caps of a
//! quarter disc, the lune of a half disc (both poles) and a pointed cone, each turned 90, 180 and 270 degrees. The face's uv
//! loop reaches the pole up one meridian and leaves it down another, so its polygon goes through the pole repairs of the
//! face classifier (`reseat_after_pole`, `close_pole_spikes`).
//!
//! Every expected value is a closed form: a point on the curved face at the middle longitude of the turn is on the face and
//! one at the middle of the missing wedge is not; a point inside the solid at the middle longitude is In and its mirror in
//! the missing wedge is Out; a 225 degree turn cut, intersected or united with the half space x < 0 (a box) keeps the
//! wedge 0..90 or 90..225 degrees, so its volume is that angle over 360 of the full turn's (plus the box for the union).
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::classify::{point_in_face, Class, Solid, Where};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::{Body, FaceId};
use ck_topo::check::check;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::PI;

const R: f64 = 5.0;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

#[derive(Clone, Copy, Debug)]
enum Shape {
    /// quarter disc above the equator: the cap reaches the north pole
    North,
    /// quarter disc below the equator: the cap reaches the south pole
    South,
    /// half disc: the lune runs from pole to pole
    Lune,
    /// right triangle, apex on the axis at z = R: a pointed cone
    Cone,
}

impl Shape {
    /// volume of the full turn
    fn full(self) -> f64 {
        match self {
            Shape::North | Shape::South => 2.0 / 3.0 * PI * R.powi(3),
            Shape::Lune => 4.0 / 3.0 * PI * R.powi(3),
            Shape::Cone => PI * R.powi(3) / 3.0,
        }
    }

    /// (radius from the axis, z) of points on the curved face at latitude fraction `f` (0 = rim / equator, 1 = pole)
    fn on_face(self, f: f64) -> (f64, f64) {
        let lat = f * PI / 2.0;
        match self {
            Shape::North => (R * lat.cos(), R * lat.sin()),
            Shape::South => (R * lat.cos(), -R * lat.sin()),
            // the lune: f in -1..1 from the south pole to the north
            Shape::Lune => (R * lat.cos(), R * lat.sin()),
            Shape::Cone => (R * (1.0 - f), R * f),
        }
    }

    fn profile(self) -> Profile {
        let (o, r, t, b) = (v(0.0, 0.0), v(R, 0.0), v(0.0, R), v(0.0, -R));
        let segs = match self {
            Shape::North => vec![ProfileSeg::line("e1", o, r), ProfileSeg::arc("e2", o, r, t), ProfileSeg::line("e3", t, o)],
            Shape::South => vec![ProfileSeg::line("e1", o, b), ProfileSeg::arc("e2", o, b, r), ProfileSeg::line("e3", r, o)],
            Shape::Lune => vec![ProfileSeg::arc("e1", o, b, t), ProfileSeg::line("e2", t, b)],
            Shape::Cone => vec![ProfileSeg::line("e1", o, r), ProfileSeg::line("e2", r, t), ProfileSeg::line("e3", t, o)],
        };
        // the sketch plane is XZ: profile x is the radius, profile y is z
        let frame = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Z, z: -Vec3::Y };
        Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }])
    }

    fn body(self, deg: f64) -> Body {
        revolve("F3", &self.profile(), Vec3::ZERO, Vec3::Z, 0.0, deg.to_radians()).unwrap()
    }
}

const SHAPES: [Shape; 4] = [Shape::North, Shape::South, Shape::Lune, Shape::Cone];

fn at(long_deg: f64, (rho, z): (f64, f64)) -> Vec3 {
    let a = long_deg.to_radians();
    Vec3::new(rho * a.cos(), rho * a.sin(), z)
}

fn curved_face(b: &Body) -> FaceId {
    let fs: Vec<FaceId> = b.face_ids().filter(|&f| matches!(b.face(f).surface, Surface::Sphere { .. } | Surface::Cone { .. })).collect();
    assert_eq!(fs.len(), 1, "one curved face");
    fs[0]
}

/// Points on the curved face at the middle longitude of the turn are on it, points at the middle of the missing wedge are
/// not, from the rim to a hair off the pole.
#[test]
fn points_on_the_curved_face_of_a_partial_revolve_through_a_pole() {
    for shape in SHAPES {
        for deg in [90.0, 180.0, 270.0] {
            let b = shape.body(deg);
            assert!(check(&b, 1e-6).is_empty(), "{shape:?} {deg}: {:?}", check(&b, 1e-6));
            let f = curved_face(&b);
            let fracs: &[f64] = match shape {
                Shape::Lune => &[-0.97, -0.6, -0.1, 0.1, 0.6, 0.97],
                _ => &[0.05, 0.4, 0.8, 0.97],
            };
            for &fr in fracs {
                let p = shape.on_face(fr);
                for long in [0.1 * deg, 0.5 * deg, 0.9 * deg] {
                    assert_eq!(point_in_face(&b, f, at(long, p), 1e-6), Where::In, "{shape:?} {deg}: longitude {long}, latitude {fr}");
                }
                for long in [deg + 0.1 * (360.0 - deg), 0.5 * (360.0 + deg), deg + 0.9 * (360.0 - deg)] {
                    assert_eq!(point_in_face(&b, f, at(long, p), 1e-6), Where::Out, "{shape:?} {deg}: longitude {long}, latitude {fr}");
                }
            }
        }
    }
}

/// Points inside the solid at the middle longitude are In, the same points turned into the missing wedge are Out (the rays
/// cross the curved face near and far from the pole).
#[test]
fn points_inside_a_partial_revolve_through_a_pole() {
    for shape in SHAPES {
        for deg in [90.0, 180.0, 270.0] {
            let b = shape.body(deg);
            let solid = Solid::new(&b, 1e-6);
            let fracs: &[f64] = match shape {
                Shape::Lune => &[-0.9, -0.3, 0.3, 0.9],
                _ => &[0.1, 0.5, 0.9],
            };
            for &fr in fracs {
                let (rho, z) = shape.on_face(fr);
                // half way to the axis: inside the section
                let p = (0.5 * rho, if matches!(shape, Shape::Cone) { 0.5 * z } else { z * 0.9 });
                assert_eq!(solid.classify(at(0.5 * deg, p), Vec3::X), Class::In, "{shape:?} {deg}: {p:?} in the turn");
                assert_eq!(solid.classify(at(0.5 * (360.0 + deg), p), Vec3::X), Class::Out, "{shape:?} {deg}: {p:?} in the gap");
            }
        }
    }
}

/// The box `x in [-20, 0]` (the half space x < 0 about the part).
fn half_space() -> Body {
    let p = [v(-20.0, -20.0), v(0.0, -20.0), v(0.0, 20.0), v(-20.0, 20.0)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    let prof = Profile::new(Frame::identity(), vec![ProfileRegion { outer: lp, holes: vec![] }]);
    extrude("F9", &prof, ExtrudeOpts { s0: -20.0, s1: 20.0, dir: None, draft: 0.0 }).unwrap()
}

/// A 225 degree turn against the half space x < 0 (which cuts it on the meridian plane at 90 degrees, through the pole):
/// the cut keeps 0..90 degrees, the intersection 90..225, the union adds the box to 0..90.
#[test]
fn partial_revolve_through_a_pole_against_a_half_space() {
    let bx = half_space();
    let box_vol = 20.0 * 40.0 * 40.0;
    for shape in SHAPES {
        let b = shape.body(225.0);
        let full = shape.full();
        let m = ck_topo::mass::mass_props(&b).volume;
        assert!((m - 225.0 / 360.0 * full).abs() < 1e-6 * full, "{shape:?}: revolve {m}");
        for (op, want) in [(Op::Cut, 90.0 / 360.0 * full), (Op::Intersect, 135.0 / 360.0 * full), (Op::Union, box_vol + 90.0 / 360.0 * full)] {
            let r = boolean(&b, &bx, op, 1e-6).unwrap_or_else(|e| panic!("{shape:?} {op:?}: {e}"));
            assert!(r.mismatch.is_none(), "{shape:?} {op:?}: {:?}", r.mismatch);
            assert!(check(&r.body, 1e-6).is_empty(), "{shape:?} {op:?}: {:?}", check(&r.body, 1e-6));
            let got = ck_topo::mass::mass_props(&r.body).volume;
            assert!((got - want).abs() < 1e-6 * want, "{shape:?} {op:?}: volume {got} vs {want}");
        }
    }
}
