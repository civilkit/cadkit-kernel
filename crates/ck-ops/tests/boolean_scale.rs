//! The boolean must not depend on the size of the model: the tangent/near-coincident cases of benchmark corpus scaled by 1e-4 and
//! 1e4 keep their closed-form volumes (the weld distance follows the size of the operands). Closed forms: a polygon clip
//! (convex), the lens of two circles, and axis-aligned boxes.
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use ck_topo::mass::mass_props;

const SCALES: [f64; 3] = [1e-4, 1.0, 1e4];

fn frame() -> Frame {
    Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }
}
fn prism(pts: &[Vec2], z0: f64, z1: f64) -> Body {
    let n = pts.len();
    let outer = ProfileLoop::new((0..n).map(|i| ProfileSeg::line(&format!("e{}", i + 1), pts[i], pts[(i + 1) % n])).collect());
    extrude("E", &Profile::new(frame(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts { s0: z0, s1: z1, dir: None, draft: 0.0 }).unwrap()
}
fn cyl(cx: f64, r: f64, z0: f64, z1: f64) -> Body {
    let outer = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(cx, 0.0), r)]);
    extrude("E", &Profile::new(frame(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts { s0: z0, s1: z1, dir: None, draft: 0.0 }).unwrap()
}
fn vol(b: &Body) -> f64 {
    mass_props(b).volume
}
/// Area of convex polygon `p` clipped by convex counter-clockwise polygon `c` (Sutherland-Hodgman).
fn clip(p: &[Vec2], c: &[Vec2]) -> f64 {
    let mut out = p.to_vec();
    for i in 0..c.len() {
        let (a, b) = (c[i], c[(i + 1) % c.len()]);
        let side = |q: Vec2| (b - a).cross(q - a);
        let inp = std::mem::take(&mut out);
        for j in 0..inp.len() {
            let (s, e) = (inp[j], inp[(j + 1) % inp.len()]);
            let (ds, de) = (side(s), side(e));
            if de >= 0.0 {
                if ds < 0.0 {
                    out.push(s + (e - s) * (ds / (ds - de)));
                }
                out.push(e);
            } else if ds >= 0.0 {
                out.push(s + (e - s) * (ds / (ds - de)));
            }
        }
    }
    let n = out.len();
    (0..n).map(|i| out[i].cross(out[(i + 1) % n])).sum::<f64>().abs() * 0.5
}
fn check(what: &str, k: f64, got: f64, want: f64, rel: f64) {
    assert!((got - want).abs() <= rel * want.abs(), "{what} at scale {k:e}: volume {got:e} against {want:e}");
}

/// A square of side 1e-3 and the same turned 1.2 degrees about a corner, both extruded 1e-3 (tangent/small-cube-turned-about-its-edge-common).
#[test]
fn square_turned_about_its_corner_common_follows_scale() {
    for k in SCALES {
        let s = 10.0 * k;
        let (sn, cs) = 1.2f64.to_radians().sin_cos();
        let sq = [Vec2::new(0.0, 0.0), Vec2::new(s, 0.0), Vec2::new(s, s), Vec2::new(0.0, s)];
        let turned = sq.map(|p| Vec2::new(p.x * cs - p.y * sn, p.x * sn + p.y * cs));
        let want = clip(&turned, &sq) * s;
        let r = boolean(&prism(&sq, 0.0, s), &prism(&turned, 0.0, s), Op::Intersect, 1e-6).unwrap_or_else(|e| panic!("scale {k:e}: {e}"));
        check("turned square common", k, vol(&r.body), want, 1e-9);
    }
}

/// Two cylinders of radius r slid d apart (d = r / 50): the lens of the circles, 2 r^2 acos(d / 2r) - (d / 2) sqrt(4 r^2 - d^2),
/// times the height; the union is twice a cylinder less the common part (tangent/small-cylinder-slid-a-fiftieth-*).
#[test]
fn slid_cylinders_follow_scale() {
    for k in SCALES {
        let (r, d, h) = (7.5 * k, 0.15 * k, 15.0 * k);
        let lens = 2.0 * r * r * (d / (2.0 * r)).acos() - 0.5 * d * (4.0 * r * r - d * d).sqrt();
        let common = boolean(&cyl(0.0, r, 0.0, h), &cyl(d, r, 0.0, h), Op::Intersect, 1e-6).unwrap_or_else(|e| panic!("scale {k:e}: {e}"));
        check("slid cylinders common", k, vol(&common.body), lens * h, 1e-9);
        let union = boolean(&cyl(0.0, r, 0.0, h), &cyl(d, r, 0.0, h), Op::Union, 1e-6).unwrap_or_else(|e| panic!("scale {k:e}: {e}"));
        let cut = boolean(&cyl(0.0, r, 0.0, h), &cyl(d, r, 0.0, h), Op::Cut, 1e-6).unwrap_or_else(|e| panic!("scale {k:e}: {e}"));
        check("slid cylinders cut", k, vol(&cut.body), (std::f64::consts::PI * r * r - lens) * h, 1e-9);
        check("slid cylinders union", k, vol(&union.body), 2.0 * std::f64::consts::PI * r * r * h - lens * h, 1e-9);
    }
}

/// A block 10 x 6 x 4 and a second one a hair larger and lower (1e-7 .. 1e-5, in tenths of a micron of the unscaled size):
/// the union is the sum of the two less their overlap (tangent/boxes-a-hair-apart-united).
#[test]
#[ignore = "open: the 1e-5 hair of the second block is dropped at every weld distance down to 1e-7, and refused (openEdge) below that"]
fn boxes_a_hair_apart_united_follows_scale() {
    for k in SCALES {
        let u = |x: f64| x * k;
        let a = prism(&[Vec2::new(0.0, 0.0), Vec2::new(u(10.0), 0.0), Vec2::new(u(10.0), u(6.0)), Vec2::new(0.0, u(6.0))], 0.0, u(4.0));
        let (x0, x1, y0, y1, z0, z1) = (-1e-7, 10.000001, 2e-7, 5.99999999, -1e-5, 4.00000005);
        let b = prism(&[Vec2::new(u(x0), u(y0)), Vec2::new(u(x1), u(y0)), Vec2::new(u(x1), u(y1)), Vec2::new(u(x0), u(y1))], u(z0), u(z1));
        let vb = u(x1 - x0) * u(y1 - y0) * u(z1 - z0);
        let inter = (u(10.0) - 0.0).min(u(x1)) - 0.0f64.max(u(x0));
        let overlap = inter * (u(6.0).min(u(y1)) - 0.0f64.max(u(y0))) * u(4.0);
        let want = u(10.0) * u(6.0) * u(4.0) + vb - overlap;
        let r = boolean(&a, &b, Op::Union, 1e-6).unwrap_or_else(|e| panic!("scale {k:e}: {e}"));
        check("hair-apart boxes united", k, vol(&r.body), want, 1e-9);
    }
}

