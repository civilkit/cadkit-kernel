//! The contact test of motion studies through per-component search trees (`motion_contact`, [`ContactTreeMode`]) gives exactly
//! the answers of the whole-list scan, so motion replies are unchanged byte for byte:
//! * synthetic triangle scenes (cubes, cylinders, spheres, thin plates) at many poses: touching, coincident, thin, nested and
//!   just-missing geometry, faces edge-on to the containment ray, a random crowd, the fixed scenery group; every
//!   `contacts` list, `first_contact` and `baseline` is the same with the trees off, on and checked (bit for bit), the checked
//!   mode counts no difference, and an FNV-1a hash of all of them is saved;
//! * whole `solvePoses` / `sweepDriver` replies (FNV-1a 64) of a slider-crank engine and a hinged arm with the contact check on
//!   (crossings, near misses under a clearance, coincident cylinders, a part swung into a block), the same off, on and checked;
//! * the trees look at far fewer triangles than the scan (work counters; timings print with `--nocapture`, not asserted).
//!
//! Small and synthetic: a few seconds.

use ck_core::linalg::Vec3;
use ck_json::Json;
use ck_model::features::mate::Xf;
use ck_model::features::motion_contact::{contact_mismatches, contact_tree_mode, contact_work, set_contact_tree_mode, Contact, ContactTreeMode, Exempt, Kind, Scene, Tri, EPS_SIDE, TOUCH};
use ck_model::features::{mate, motion, Brep};
use ck_model::regen::{regen, RegenOpts};
use ck_model::Part;
use std::time::Instant;

fn fnv(h: &mut u64, s: &str) {
    for b in s.bytes() {
        *h ^= b as u64;
        *h = h.wrapping_mul(0x100000001b3);
    }
}
const FNV0: u64 = 0xcbf29ce484222325;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

// ------------------------------------------------------------------ meshes

/// A box, each face split into `n` x `n` quads (two triangles each).
fn cuboid(lo: Vec3, hi: Vec3, n: usize) -> Vec<Tri> {
    let mut t = vec![];
    let lerp = |a: f64, b: f64, k: usize| a + (b - a) * k as f64 / n as f64;
    for ax in 0..3 {
        let (u, w) = ((ax + 1) % 3, (ax + 2) % 3);
        for side in [lo.get(ax), hi.get(ax)] {
            for i in 0..n {
                for j in 0..n {
                    let p = |a: usize, b: usize| {
                        let mut c = [0.0; 3];
                        c[ax] = side;
                        c[u] = lerp(lo.get(u), hi.get(u), a);
                        c[w] = lerp(lo.get(w), hi.get(w), b);
                        v(c[0], c[1], c[2])
                    };
                    t.push([p(i, j), p(i + 1, j), p(i + 1, j + 1)]);
                    t.push([p(i, j), p(i + 1, j + 1), p(i, j + 1)]);
                }
            }
        }
    }
    t
}

/// A closed cylinder along z, radius `r`, from `z0` to `z1`, `seg` sides.
fn cylinder(r: f64, z0: f64, z1: f64, seg: usize) -> Vec<Tri> {
    let mut t = vec![];
    let p = |k: usize, z: f64| {
        let a = std::f64::consts::TAU * k as f64 / seg as f64;
        v(r * a.cos(), r * a.sin(), z)
    };
    for k in 0..seg {
        let k1 = (k + 1) % seg;
        t.push([p(k, z0), p(k1, z0), p(k1, z1)]);
        t.push([p(k, z0), p(k1, z1), p(k, z1)]);
        t.push([v(0.0, 0.0, z0), p(k1, z0), p(k, z0)]);
        t.push([v(0.0, 0.0, z1), p(k, z1), p(k1, z1)]);
    }
    t
}

/// A UV sphere of radius `r` at `c`.
fn sphere(c: Vec3, r: f64, seg: usize) -> Vec<Tri> {
    let mut t = vec![];
    let p = |i: usize, j: usize| {
        let th = std::f64::consts::PI * i as f64 / seg as f64;
        let ph = std::f64::consts::TAU * j as f64 / (2 * seg) as f64;
        c + v(r * th.sin() * ph.cos(), r * th.sin() * ph.sin(), r * th.cos())
    };
    for i in 0..seg {
        for j in 0..2 * seg {
            let j1 = (j + 1) % (2 * seg);
            if i > 0 {
                t.push([p(i, j), p(i, j1), p(i + 1, j1)]);
            }
            if i + 1 < seg {
                t.push([p(i, j), p(i + 1, j1), p(i + 1, j)]);
            }
        }
    }
    t
}

fn moved(t: &[Tri], x: &Xf) -> Vec<Tri> {
    t.iter().map(|t| [x.point(t[0]), x.point(t[1]), x.point(t[2])]).collect()
}

fn rot(axis: Vec3, deg: f64) -> Xf {
    Xf::rotation(axis, deg.to_radians())
}
fn tr(x: f64, y: f64, z: f64) -> Xf {
    Xf::translation(v(x, y, z))
}

/// Deterministic generator (no crate).
struct Lcg(u64);
impl Lcg {
    fn f(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn xf(&mut self, spread: f64) -> Xf {
        let axis = v(self.f() - 0.5, self.f() - 0.5, self.f() - 0.5);
        let r = rot(axis, 360.0 * self.f());
        tr(spread * (self.f() - 0.5), spread * (self.f() - 0.5), spread * (self.f() - 0.5)).compose(&r)
    }
}

// ------------------------------------------------------------------ scenes

/// Components (local triangles, base placement identity), the scenery, and the poses to check (one placement per component).
struct Case {
    name: &'static str,
    parts: Vec<Vec<Tri>>,
    scenery: Vec<Tri>,
    poses: Vec<Vec<Xf>>,
}

impl Case {
    fn scene(&self) -> Scene {
        let mut g = self.parts.clone();
        g.push(self.scenery.clone());
        Scene::from_triangles(g, vec![Xf::IDENTITY; self.parts.len()], (0..self.parts.len()).map(|k| format!("P{k}")).collect())
    }
}

/// Rotations every relation is also checked under (the same one for all parts, so touching stays touching).
fn frames() -> Vec<Xf> {
    vec![Xf::IDENTITY, rot(v(1.0, 2.0, 3.0), 47.0), tr(3.0, -2.0, 7.0).compose(&rot(v(0.0, 1.0, 0.0), 90.0))]
}

/// A rotation taking +x onto the containment ray's direction: the cube faces normal to y and z then hold the ray's direction
/// (edge-on triangles).
fn ray_frame() -> Xf {
    let d = v(1.0, 3.1e-3, 1.7e-3);
    let ax = v(1.0, 0.0, 0.0).cross(d);
    let ang = (d.x / d.len()).acos();
    Xf::rotation(ax, ang)
}

fn cases() -> Vec<Case> {
    let mut out = vec![];
    let cube = cuboid(v(0.0, 0.0, 0.0), v(10.0, 10.0, 10.0), 4);
    // touching, crossing and just missing along x, y and a diagonal: gaps around EPS_SIDE, TOUCH and the clearances
    let gaps = [-1.0, -1e-3, -EPS_SIDE, 0.0, 1e-12, 1e-9, 0.5 * EPS_SIDE, EPS_SIDE - 1e-9, EPS_SIDE, EPS_SIDE + 1e-9, 0.01, TOUCH - 1e-9, TOUCH, TOUCH + 1e-9, 0.25, 0.999, 1.0, 1.001, 3.0];
    let mut poses = vec![];
    for f in frames() {
        for g in gaps {
            for d in [v(10.0 + g, 0.0, 0.0), v(0.0, 10.0 + g, 3.0), v(10.0 + g, 10.0 + g, 10.0 + g), v(10.0 + g, 5.0, -2.5)] {
                poses.push(vec![f, f.compose(&tr(d.x, d.y, d.z))]);
            }
        }
    }
    out.push(Case { name: "two cubes, touching and just missing", parts: vec![cube.clone(), cube.clone()], scenery: vec![], poses });

    // coincident: the same cube twice at the same pose, and a hair apart
    let mut poses = vec![];
    for f in frames() {
        for e in [0.0, 1e-12, 1e-9, 1e-6, EPS_SIDE] {
            poses.push(vec![f, f.compose(&tr(e, 0.0, 0.0))]);
            poses.push(vec![f, f.compose(&tr(e, e, -e))]);
        }
    }
    out.push(Case { name: "coincident cubes", parts: vec![cube.clone(), cube.clone()], scenery: vec![], poses });

    // nested: a small cube, sphere and cylinder inside a big cube (deep, near the wall, touching the wall from inside, poking out)
    let small = cuboid(v(0.0, 0.0, 0.0), v(2.0, 2.0, 2.0), 3);
    let ball = sphere(v(0.0, 0.0, 0.0), 1.5, 10);
    let pin = cylinder(1.0, 0.0, 4.0, 24);
    let mut poses = vec![];
    for f in frames().into_iter().chain([ray_frame()]) {
        for o in [v(4.0, 4.0, 4.0), v(1e-3, 4.0, 4.0), v(EPS_SIDE, 4.0, 4.0), v(0.0, 4.0, 4.0), v(-1e-3, 4.0, 4.0), v(8.0, 8.0, 8.0), v(9.0, 4.0, 4.0), v(-1.0, -1.0, -1.0), v(12.0, 4.0, 4.0)] {
            poses.push(vec![f, f.compose(&tr(o.x, o.y, o.z)), f.compose(&tr(o.x + 1.5, o.y + 1.5, o.z + 1.5)), f.compose(&tr(o.x + 1.0, o.y + 1.0, o.z))]);
        }
    }
    out.push(Case { name: "nested in a cube", parts: vec![cube.clone(), small.clone(), ball.clone(), pin.clone()], scenery: vec![], poses });

    // nested spheres and a pin in a bore: concentric, radial clearance 0 (coincident walls), 1e-3, a hair
    let bore_r = [1.0, 1.0 + 1e-9, 1.0 + 1e-3, 1.0 + EPS_SIDE, 1.2];
    for (k, r) in bore_r.iter().enumerate() {
        let name: &'static str = ["pin in bore 0", "pin in bore 1e-9", "pin in bore 1e-3", "pin in bore eps", "pin in bore 0.2"][k];
        let bore = cylinder(*r, -5.0, 5.0, 24);
        let mut poses = vec![];
        for f in frames().into_iter().chain([ray_frame()]) {
            for (dz, spin) in [(0.0, 0.0), (-2.0, 7.5), (3.0, 15.0), (4.0, 1.0), (6.0, 30.0), (-9.0, 0.0), (-10.0, 3.0)] {
                poses.push(vec![f, f.compose(&tr(0.0, 0.0, dz)).compose(&rot(v(0.0, 0.0, 1.0), spin))]);
            }
            poses.push(vec![f, f.compose(&tr(0.05, 0.0, 0.0))]);
        }
        out.push(Case { name, parts: vec![bore, pin.clone()], scenery: vec![], poses });
    }
    let mut poses = vec![];
    for f in frames() {
        for d in [0.0, 1.0, 3.4, 3.5, 3.5 + 1e-9, 3.5 + EPS_SIDE, 4.0, 8.0, 8.5, 9.0] {
            poses.push(vec![f, f.compose(&tr(d, 0.0, 0.0)), f.compose(&tr(-d, d * 0.5, 0.0))]);
        }
    }
    out.push(Case { name: "nested spheres", parts: vec![sphere(v(0.0, 0.0, 0.0), 5.0, 16), ball.clone(), sphere(v(0.0, 0.0, 0.0), 0.5, 6)], scenery: vec![], poses });

    // thin plates (thicker and thinner than EPS_SIDE) through, on and inside a cube
    for (k, th) in [0.01, 1e-3].iter().enumerate() {
        let name: &'static str = ["thin plate 0.01", "thin plate 1e-3"][k];
        let plate = cuboid(v(0.0, 0.0, 0.0), v(6.0, 6.0, *th), 2);
        let mut poses = vec![];
        for f in frames().into_iter().chain([ray_frame()]) {
            for o in [v(2.0, 2.0, 5.0), v(2.0, 2.0, 10.0), v(2.0, 2.0, 10.0 + 1e-9), v(2.0, 2.0, -th), v(2.0, 2.0, -th - EPS_SIDE), v(7.0, 2.0, 5.0), v(10.0, 2.0, 5.0), v(-6.0, 2.0, 5.0), v(2.0, 2.0, 10.0 - th / 2.0)] {
                poses.push(vec![f, f.compose(&tr(o.x, o.y, o.z))]);
                poses.push(vec![f, f.compose(&tr(o.x, o.y, o.z)).compose(&rot(v(1.0, 0.0, 0.0), 90.0))]);
            }
        }
        out.push(Case { name, parts: vec![cube.clone(), plate], scenery: vec![], poses });
    }

    // edge-on to the containment ray: cubes whose faces hold the ray's direction, nested and side by side
    let mut poses = vec![];
    let rf = ray_frame();
    for o in [v(4.0, 4.0, 4.0), v(4.0, 0.0, 4.0), v(4.0, 1e-9, 4.0), v(4.0, 8.0, 8.0), v(0.0, 0.0, 0.0), v(-3.0, 4.0, 4.0), v(10.0, 4.0, 4.0)] {
        poses.push(vec![rf, rf.compose(&tr(o.x, o.y, o.z)), rf.compose(&tr(o.x + 0.25, o.y + 0.25, o.z + 0.25))]);
        poses.push(vec![rf, rf.compose(&tr(o.x, o.y, o.z)).compose(&rot(v(1.0, 0.0, 0.0), 1e-7)), rf.compose(&tr(o.x, o.y, o.z))]);
        // the container tilted by 1e-9 .. 1e-11 degrees off edge-on: determinants just above the ray test's 1e-14 floor
        for tilt in [1e-9, 3e-10, 5e-11, 1e-11] {
            for ax in [v(0.0, 0.0, 1.0), v(0.0, 1.0, 1.0), v(0.0, 1.0, 0.0)] {
                let c = rf.compose(&rot(ax, tilt));
                poses.push(vec![c, c.compose(&tr(o.x, o.y, o.z)), c.compose(&tr(o.x + 0.25, o.y + 0.25, o.z + 0.25))]);
            }
        }
    }
    out.push(Case { name: "edge-on to the ray", parts: vec![cube.clone(), small.clone(), cuboid(v(0.0, 0.0, 0.0), v(1.0, 1.0, 1.0), 1)], scenery: vec![], poses });

    // a random crowd of mixed parts over a fixed scenery slab
    let mut rng = Lcg(0x5eed_c0de);
    let mut parts = vec![];
    for k in 0..14 {
        parts.push(match k % 4 {
            0 => cuboid(v(-2.0, -1.0, -1.5), v(2.0, 1.0, 1.5), 2),
            1 => cylinder(1.2, -2.5, 2.5, 18),
            2 => sphere(v(0.0, 0.0, 0.0), 1.6, 8),
            _ => cuboid(v(-3.0, -3.0, -0.02), v(3.0, 3.0, 0.02), 1),
        });
    }
    let scenery = cuboid(v(-12.0, -12.0, -14.0), v(12.0, 12.0, -6.0), 6);
    let mut poses: Vec<Vec<Xf>> = vec![];
    for _ in 0..40 {
        poses.push((0..parts.len()).map(|_| rng.xf(20.0)).collect());
    }
    // and one pose with a part left where it was (it is not moved, so pairs of two such are skipped)
    let mut p0: Vec<Xf> = poses[0].clone();
    p0[0] = Xf::IDENTITY;
    p0[1] = Xf::IDENTITY;
    poses.push(p0);
    out.push(Case { name: "random crowd", parts, scenery, poses });
    out
}

// ------------------------------------------------------------------ the comparison

fn fmt_c(c: &Contact) -> String {
    format!("{} {} {} {:016x} {:016x} {:016x} {:016x}", c.a, c.b, if c.kind == Kind::Cross { "x" } else { "n" }, c.distance.to_bits(), c.at.x.to_bits(), c.at.y.to_bits(), c.at.z.to_bits())
}
fn fmt_ex(e: &Exempt) -> String {
    format!("all {:?} near {:?}", e.all, e.near)
}

/// Every answer of the contact test on `case`, as text: per pose and clearance the whole list, the first contact, the stopping
/// list, and the baseline; and the lists with the first pose's baseline exempt.
fn answers(case: &Case, sc: &Scene) -> Vec<String> {
    let mut out = vec![];
    let ex0 = sc.baseline(&case.poses[0]);
    for (k, p) in case.poses.iter().enumerate() {
        let ex = sc.baseline(p);
        out.push(format!("{k} baseline {}", fmt_ex(&ex)));
        for cl in [0.0, 1e-3, TOUCH, 1.0] {
            let all: Vec<String> = sc.contacts(p, cl, &Exempt::default(), false).iter().map(fmt_c).collect();
            let first = sc.first_contact(p, cl, &Exempt::default()).map(|c| fmt_c(&c));
            let stop: Vec<String> = sc.contacts(p, cl, &Exempt::default(), true).iter().map(fmt_c).collect();
            let exm: Vec<String> = sc.contacts(p, cl, &ex0, false).iter().map(fmt_c).collect();
            assert_eq!(first.as_ref(), all.first(), "{} pose {k}: first_contact is the first of the list", case.name);
            assert_eq!(stop.first(), all.first());
            out.push(format!("{k} {cl} all {all:?} stop {stop:?} exempt {exm:?}"));
        }
    }
    out
}

fn with_mode<T>(m: ContactTreeMode, f: impl FnOnce() -> T) -> T {
    let prev = set_contact_tree_mode(m);
    let r = f();
    set_contact_tree_mode(prev);
    r
}

/// FNV-1a 64 of all synthetic answers, taken on the build machine with the trees off (the scan); on and checked gave the same.
const SYNTH_GOLDEN: u64 = 0x5ee1e8be970b8e0d;

#[test]
fn synthetic_answers_are_the_same_with_the_trees_off_on_and_checked() {
    assert_eq!(contact_tree_mode(), ContactTreeMode::On, "the trees are the default");
    let mut h = FNV0;
    let (mut cross, mut near, mut lists) = (0usize, 0usize, 0usize);
    let w0 = contact_work();
    for case in cases() {
        let sc = case.scene();
        let off = with_mode(ContactTreeMode::Off, || answers(&case, &sc));
        let m0 = contact_mismatches();
        let checked = with_mode(ContactTreeMode::Checked, || answers(&case, &sc));
        assert_eq!(contact_mismatches(), m0, "{}: the checked mode found a difference", case.name);
        let on = with_mode(ContactTreeMode::On, || answers(&case, &sc));
        for ((a, b), c) in off.iter().zip(&on).zip(&checked) {
            assert!(a == b && a == c, "{}: off / on / checked differ\n off {a}\n on  {b}\n chk {c}", case.name);
        }
        let cx = off.iter().map(|s| s.matches(" x ").count()).sum::<usize>();
        let nr = off.iter().map(|s| s.matches(" n ").count()).sum::<usize>();
        println!("CASE {:<40} poses {:>3} crossings {cx:>5} near {nr:>5}", case.name, case.poses.len());
        cross += cx;
        near += nr;
        lists += off.len();
        for s in &off {
            fnv(&mut h, s);
            fnv(&mut h, "\n");
        }
    }
    let w = contact_work();
    println!("SYNTH lists {lists} crossings {cross} near {near} always-tested rays {} hash 0x{h:016x}", w.always - w0.always);
    // the cases do exercise what they are for
    assert!(cross > 50 && near > 50, "{cross} {near}");
    assert!(w.always > w0.always, "no triangle was edge-on to the ray: the edge-on case does not test what it should");
    assert_eq!(h, SYNTH_GOLDEN, "synthetic answers changed: 0x{h:016x}");
}

#[test]
fn the_trees_look_at_far_fewer_triangles() {
    // a dense fixed block and moving parts around and inside it
    let block = cuboid(v(-20.0, -20.0, -20.0), v(20.0, 20.0, 20.0), 40);
    let mut parts = vec![block];
    for k in 0..12 {
        parts.push(if k % 2 == 0 { cylinder(1.0, -3.0, 3.0, 32) } else { cuboid(v(-1.0, -1.0, -1.0), v(1.0, 1.0, 1.0), 6) });
    }
    let mut rng = Lcg(42);
    let poses: Vec<Vec<Xf>> = (0..30)
        .map(|_| {
            let mut p: Vec<Xf> = (0..parts.len()).map(|_| rng.xf(44.0)).collect();
            p[0] = Xf::IDENTITY;
            p
        })
        .collect();
    let case = Case { name: "block", parts, scenery: vec![], poses };
    let sc = case.scene();
    let run = |m: ContactTreeMode| {
        with_mode(m, || {
            let w0 = contact_work();
            let t = Instant::now();
            let mut txt = vec![];
            for p in &case.poses {
                txt.push(sc.contacts(p, 0.1, &Exempt::default(), false).iter().map(fmt_c).collect::<Vec<_>>().join(";"));
            }
            let s = t.elapsed().as_secs_f64();
            let w = contact_work();
            (txt, s, w.tri_boxes - w0.tri_boxes, w.rays - w0.rays)
        })
    };
    let (a, sa, ba, ra) = run(ContactTreeMode::Off);
    let (b, sb, bb, rb) = run(ContactTreeMode::On);
    let (c, sc2, bc, rc) = run(ContactTreeMode::Off);
    let (d, sd, bd, rd) = run(ContactTreeMode::On);
    assert!(a == b && a == c && a == d);
    let n = case.poses.len() as f64;
    println!("TIMING block: {} triangles; scan {:.3} / {:.3} ms per pose ({ba} boxes, {ra} rays); trees {:.3} / {:.3} ms per pose ({bb} boxes, {rb} rays)", sc.triangles(0), sa * 1e3 / n, sc2 * 1e3 / n, sb * 1e3 / n, sd * 1e3 / n);
    assert_eq!((ba, ra), (bc, rc));
    assert_eq!((bb, rb), (bd, rd));
    assert!(bb * 4 < ba, "boxes: trees {bb}, scan {ba}");
    assert!(rb * 4 < ra.max(1) || ra == 0, "rays: trees {rb}, scan {ra}");
}

// ------------------------------------------------------------------ whole replies (as motion_face_index)

fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate_f(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}
fn part(f: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}
fn rect_sk(id: &str, x0: f64, x1: f64, y0: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}
fn circle_sk(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
}
fn extrude(id: &str, sk: &str, op: &str, end: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"{end}","depth":{depth}}}"#)
}
fn plate(x0: f64, x1: f64, holes: &[f64], hole_r: f64) -> String {
    let mut f = vec![rect_sk("F1", x0, x1, -5.0, 5.0), extrude("F2", "F1", "add", "blind", 5.0)];
    for (k, hx) in holes.iter().enumerate() {
        let (sk, ex) = (format!("F{}", 3 + 2 * k), format!("F{}", 4 + 2 * k));
        f.push(circle_sk(&sk, "top", *hx, 0.0, hole_r));
        f.push(extrude(&ex, &sk, "cut", "throughBoth", 5.0));
    }
    part(&f.join(","))
}
fn ground() -> String {
    part(&[rect_sk("F1", -60.0, 60.0, -20.0, 20.0), extrude("F2", "F1", "add", "blind", 5.0), circle_sk("F3", "top", 0.0, 0.0, 3.0), extrude("F4", "F3", "add", "blind", 10.0)].join(","))
}
fn cyl_x(len: f64, pin: Option<f64>) -> String {
    let mut f = vec![circle_sk("F1", "yz", 0.0, 0.0, 6.0), extrude("F2", "F1", "add", "blind", len)];
    if let Some(px) = pin {
        f.push(circle_sk("F3", "top", px, 0.0, 2.2));
        f.push(extrude("F4", "F3", "cut", "throughBoth", 20.0));
    }
    part(&f.join(","))
}
fn boxp(x0: f64, x1: f64, y0: f64, y1: f64, h: f64) -> String {
    part(&[rect_sk("F1", x0, x1, y0, y1), extrude("F2", "F1", "add", "blind", h)].join(","))
}

const DRV: &str = "F100";

struct Asm {
    body: ck_topo::body::Body,
    asm: mate::Assembly,
}

fn build(feats: &[String]) -> Asm {
    let p = Part::parse(&part(&feats.join(","))).unwrap();
    let mut ex = Brep::new();
    let res = regen(&p, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| (&e.feature, e.error.describe())).collect::<Vec<_>>());
    Asm { body: ex.body.clone().unwrap(), asm: ex.asm.clone() }
}

/// The slider-crank engine of motion_face_index (piston and bore of the same radius: coincident cylinders), with an optional
/// fixed block from `stop_x` to `stop_x + 10` across the pistons' line (a piston near its inner end runs into it: crossings),
/// and then also a small fixed block 0.3 beyond the circle the crank plate's corners sweep (near misses under a clearance).
fn engine(r: f64, l: f64, phases: &[f64], stop_x: Option<f64>) -> Asm {
    let mut feats = vec![ins("F1", &ground(), r#","fixed":true"#)];
    feats.push(ins("F2", &plate(-r - 6.0, r + 6.0, &[0.0, r, -r], 3.2), r#","dy":5"#));
    let mut mates = vec![mate_f(DRV, "hinge", "F4.S.e1@F2.1", "F4.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#)];
    for (k, ph) in phases.iter().enumerate() {
        let (rod, pis, bore) = (format!("F{}", 10 + 3 * k), format!("F{}", 11 + 3 * k), format!("F{}", 12 + 3 * k));
        let gap = 2.0 + 7.0 * k as f64;
        let y_rod = 10.0 + gap;
        let y_pin = y_rod + 2.5;
        let pin_x = if *ph == 0.0 { r } else { -r };
        let x0 = pin_x + l;
        feats.push(ins(&rod, &plate(-5.0, l + 5.0, &[0.0, l], 2.2), &format!(r#","dx":{pin_x},"dy":{y_rod}"#)));
        feats.push(ins(&pis, &cyl_x(16.0, Some(8.0)), &format!(r#","dx":{},"dy":{y_pin}"#, x0 - 8.0)));
        feats.push(ins(&bore, &cyl_x(400.0, None), &format!(r#","dx":-150,"dy":{y_pin},"fixed":true"#)));
        let crank_pin = if *ph == 0.0 { "F6.S.e1@F2.1" } else { "F8.S.e1@F2.1" };
        let m = 200 + 10 * k;
        mates.push(mate_f(&format!("F{m}"), "hinge", &format!("F4.S.e1@{rod}.1"), crank_pin, ""));
        mates.push(mate_f(&format!("F{}", m + 1), "distance", &format!("F2.C0@{rod}.1"), "F2.C1@F2.1", &format!(r#","distance":{gap}"#)));
        mates.push(mate_f(&format!("F{}", m + 2), "hinge", &format!("F6.S.e1@{rod}.1"), &format!("F4.S.e1@{pis}.1"), ""));
        mates.push(mate_f(&format!("F{}", m + 3), "concentric", &format!("F2.S.e1@{pis}.1"), &format!("F2.S.e1@{bore}.1"), ""));
    }
    if let Some(x) = stop_x {
        // a block at the end of the stroke, across every piston's line (y 10..60), standing on the ground
        feats.push(ins("F90", &boxp(x, x + 10.0, -10.0, 10.0, 60.0), r#","fixed":true"#));
        // a small block just off the crank plate's swing (its tip passes 0.3 from it): near misses under a clearance
        let tip = ((r + 6.0) * (r + 6.0) + 25.0f64).sqrt();
        feats.push(ins("F91", &boxp(-4.0, 4.0, -4.0, 4.0, 3.0), &format!(r#","fixed":true,"dx":0,"dy":5,"dz":{}"#, -(tip + 0.3 + 4.0))));
    }
    feats.extend(mates);
    build(&feats)
}

fn deg_msg(id: &str, degs: impl Iterator<Item = f64>, extra: &str) -> Json {
    let ps: Vec<String> = degs.map(|d| format!(r#"{{"{id}":{d}}}"#)).collect();
    ck_json::parse(&format!(r#"{{"poses":[{}]{extra}}}"#, ps.join(","))).unwrap()
}
/// The reply text without the poses' `values` (added after the goldens were taken; `motion_drive` checks them).
fn no_values(mut s: String) -> String {
    while let Some(a) = s.find(r#","values":{"#) {
        let b = a + s[a..].find('}').unwrap();
        s.replace_range(a..=b, "");
    }
    s
}
fn rep(a: &Asm, m: &Json) -> String {
    no_values(ck_json::to_string(&motion::reply(&a.body, &a.asm, m)))
}
fn sw(a: &Asm, m: &str) -> String {
    ck_json::to_string(&motion::sweep_reply(&a.body, &a.asm, &ck_json::parse(m).unwrap()))
}

struct Docs {
    one: Asm,
    stop: Asm,
    four: Asm,
}
fn docs() -> Docs {
    Docs { one: engine(25.0, 90.0, &[0.0], None), stop: engine(25.0, 90.0, &[0.0], Some(50.0)), four: engine(25.0, 90.0, &[0.0, 180.0, 180.0, 0.0], Some(50.0)) }
}

fn reply_cases(d: &Docs) -> Vec<(&'static str, String)> {
    let all = |step: f64| (0..(360.0 / step) as usize + 1).map(move |i| step * i as f64);
    vec![
        ("one contact", rep(&d.one, &deg_msg(DRV, all(20.0), ""))),
        ("one clearance 0.5", rep(&d.one, &deg_msg(DRV, all(30.0), r#","clearance":0.5"#))),
        ("stop contact", rep(&d.stop, &deg_msg(DRV, all(10.0), ""))),
        ("stop clearance 0.4", rep(&d.stop, &deg_msg(DRV, all(10.0), r#","clearance":0.4"#))),
        ("stop clearance 2", rep(&d.stop, &deg_msg(DRV, all(15.0), r#","clearance":2"#))),
        ("stop sweep", sw(&d.stop, r#"{"driver":"F100","to":360,"steps":24,"bisectTimeMs":0}"#)),
        ("stop sweep back", sw(&d.stop, r#"{"driver":"F100","from":90,"to":-270,"steps":18,"clearance":0.4,"bisectTimeMs":0}"#)),
        ("four contact", rep(&d.four, &deg_msg(DRV, all(15.0), r#","clearance":0.25"#))),
        ("four sweep", sw(&d.four, r#"{"driver":"F100","to":360,"steps":20,"clearance":0.25,"bisectTimeMs":0}"#)),
    ]
}

/// FNV-1a 64 of each reply (same order as [`reply_cases`]), taken on the build machine with the trees off (the scan, the code before
/// the trees); the trees on and checked gave the same.
const REPLY_GOLDEN: &[u64] = &[
    0xd23a66f56637a270,
    0xd54adc6d3dce956d,
    0xb768282629e7cbf8,
    0xaaed46a0210d9f00,
    0xdc8ace9edc9a4712,
    0xc2bc1e568d8b9f0f,
    0x5ac70c5c8fbad8e3,
    0xe440f8ed6ebc1597,
    0xbcabeb6afa957e16,
];

#[test]
fn replies_are_the_same_with_the_trees_off_on_and_checked() {
    let d = docs();
    let m0 = contact_mismatches();
    let off = with_mode(ContactTreeMode::Off, || reply_cases(&d));
    let checked = with_mode(ContactTreeMode::Checked, || reply_cases(&d));
    assert_eq!(contact_mismatches(), m0, "the checked mode found a difference");
    let t = Instant::now();
    let on = with_mode(ContactTreeMode::On, || reply_cases(&d));
    println!("replies with the trees: {:.3} s", t.elapsed().as_secs_f64());
    let mut hs = vec![];
    for ((a, b), c) in off.iter().zip(&on).zip(&checked) {
        assert!(a.1 == b.1 && a.1 == c.1, "{}: off / on / checked replies differ", a.0);
        let mut h = FNV0;
        fnv(&mut h, &a.1);
        println!("GOLDEN {}: 0x{h:016x} contacts {} {}", a.0, a.1.matches(r#""kind":"contact""#).count() + a.1.matches(r#""reason":"contact""#).count(), &a.1[..a.1.len().min(300)]);
        hs.push(h);
    }
    // the documents do report crossings and near misses
    let txt: String = off.iter().map(|x| x.1.as_str()).collect();
    assert!(txt.contains(r#""kind":"contact""#) && txt.contains(r#""kind":"near""#) && txt.contains(r#""reason":"contact""#), "{}", &txt[..txt.len().min(2000)]);
    assert_eq!(hs.as_slice(), REPLY_GOLDEN);
}
