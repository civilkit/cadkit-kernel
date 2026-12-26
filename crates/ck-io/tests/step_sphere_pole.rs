//! A sphere face whose bounds run through a pole of the file's sphere frame. The frame is the writer's choice, so the
//! same quarter ball arrives with its sphere axis along any direction; along some the face got no triangles, a mesh with
//! a slit, or (sense `.F.`) the part came in as surfaces. Synthetic files.
use ck_geom::Vec3;
use ck_io::step::read::read_step;
use std::collections::HashMap;
use std::f64::consts::PI;

const R: f64 = 5.0;

#[derive(Default)]
struct Step {
    text: String,
    n: u32,
    vertices: HashMap<[i64; 3], u32>,
    /// Write each circle's reference direction near the equator of a sphere frame with this axis, on the side the sign says,
    /// not towards the arc's start (any direction in its plane is allowed). A meridian's parameter is then its latitude
    /// from there, past a pole on the far side.
    equator: Option<(Vec3, f64)>,
    /// Write each circle's centre this far off along x: under the file's tolerance, over the one an exact meridian is
    /// recognised by, as exports with rounded coordinates have it.
    off_centre: f64,
}

impl Step {
    fn add(&mut self, e: String) -> u32 {
        self.n += 1;
        self.text += &format!("#{}={e};\n", self.n);
        self.n
    }
    fn triple(&mut self, kind: &str, p: Vec3) -> u32 {
        self.add(format!("{kind}('',({:.12},{:.12},{:.12}))", p.x, p.y, p.z))
    }
    fn placement(&mut self, o: Vec3, z: Vec3, x: Vec3) -> u32 {
        let (o, z, x) = (self.triple("CARTESIAN_POINT", o), self.triple("DIRECTION", z), self.triple("DIRECTION", x));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }
    fn vertex(&mut self, p: Vec3) -> u32 {
        let key = [p.x, p.y, p.z].map(|c| (c * 1e6).round() as i64);
        if let Some(&v) = self.vertices.get(&key) {
            return v;
        }
        let q = self.triple("CARTESIAN_POINT", p);
        let v = self.add(format!("VERTEX_POINT('',#{q})"));
        self.vertices.insert(key, v);
        v
    }
    /// The circle arc about `c` from `a` to `b`, counter clockwise about `axis`.
    fn arc(&mut self, c: Vec3, a: Vec3, b: Vec3, axis: Vec3) -> u32 {
        let towards = self.equator.map(|(z, s)| (z.cross(axis) + z * 0.2) * s - axis * (axis.dot(z) * 0.2 * s)).filter(|x| x.len() > 1e-6).unwrap_or(a - c);
        let place = self.placement(c + unit(0, self.off_centre), axis, towards.normalize());
        let circle = self.add(format!("CIRCLE('',#{place},{:.12})", (a - c).len()));
        let (a, b) = (self.vertex(a), self.vertex(b));
        self.add(format!("EDGE_CURVE('',#{a},#{b},#{circle},.T.)"))
    }
    fn line(&mut self, a: Vec3, b: Vec3) -> u32 {
        let (p, d) = (self.triple("CARTESIAN_POINT", a), self.triple("DIRECTION", (b - a).normalize()));
        let vector = self.add(format!("VECTOR('',#{d},1.)"));
        let line = self.add(format!("LINE('',#{p},#{vector})"));
        let (a, b) = (self.vertex(a), self.vertex(b));
        self.add(format!("EDGE_CURVE('',#{a},#{b},#{line},.T.)"))
    }
    fn face(&mut self, edges: &[(u32, bool)], surface: u32, sense: bool) -> u32 {
        let oriented: Vec<String> = edges.iter().map(|&(e, f)| format!("#{}", self.add(format!("ORIENTED_EDGE('',*,*,#{e},.{}.)", if f { "T" } else { "F" })))).collect();
        let lp = self.add(format!("EDGE_LOOP('',({}))", oriented.join(",")));
        let bound = self.add(format!("FACE_OUTER_BOUND('',#{lp},.T.)"));
        self.add(format!("ADVANCED_FACE('',(#{bound}),#{surface},.{}.)", if sense { "T" } else { "F" }))
    }
    fn plane(&mut self, o: Vec3, n: Vec3) -> u32 {
        let x = if n.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        let place = self.placement(o, n, (x - n * x.dot(n)).normalize());
        self.add(format!("PLANE('',#{place})"))
    }
    fn file(mut self, faces: &[u32]) -> String {
        let list: Vec<String> = faces.iter().map(|f| format!("#{f}")).collect();
        let shell = self.add(format!("CLOSED_SHELL('',({}))", list.join(",")));
        self.add(format!("MANIFOLD_SOLID_BREP('',#{shell})"));
        format!(
            "ISO-10303-21;\nHEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('t','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
             #900000=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n{}ENDSEC;\nEND-ISO-10303-21;\n",
            self.text
        )
    }
}

fn unit(i: usize, s: f64) -> Vec3 {
    let mut v = [0.0; 3];
    v[i] = s;
    Vec3::new(v[0], v[1], v[2])
}

/// The ball cut down to the side of each plane through the centre that its normal in `e` points to (1 to 3 planes, normals
/// at right angles), its sphere face on the given frame. `sense` false writes that face `.F.` with the same loop.
fn wedge(e: &[Vec3], axis: Vec3, x: Vec3, sense: bool) -> String {
    wedge_in(Step::default(), e, axis, x, sense)
}

fn wedge_in(mut s: Step, e: &[Vec3], axis: Vec3, x: Vec3, sense: bool) -> String {
    let o = Vec3::new(0.0, 0.0, 0.0);
    let place = s.placement(o, axis, x);
    let sphere = s.add(format!("SPHERICAL_SURFACE('',#{place},{R})"));
    let faces = match *e {
        [n] => {
            let u = if n.x.abs() < 0.9 { unit(0, 1.0) } else { unit(1, 1.0) };
            let u = (u - n * u.dot(n)).normalize() * R;
            let rim = s.arc(o, u, u, n);
            let plane = s.plane(o, -n);
            vec![s.face(&[(rim, true)], sphere, sense), s.face(&[(rim, false)], plane, true)]
        }
        [a, b] => {
            // the two planes meet along the diameter through +-c
            let c = a.cross(b);
            let (s0, n0) = (-c * R, c * R);
            // half circles from -c to +c: `p` in plane a = 0 (through +b), `q` in plane b = 0 (through +a)
            let p = s.arc(o, s0, n0, (-c).cross(b));
            let q = s.arc(o, s0, n0, (-c).cross(a));
            let diameter = s.line(s0, n0);
            let (pa, pb) = (s.plane(o, -a), s.plane(o, -b));
            // the sphere face: up `p` and down `q`, counter clockwise seen from a + b; each flat takes its half circle
            // the other way
            vec![s.face(&[(p, true), (q, false)], sphere, sense), s.face(&[(diameter, true), (p, false)], pa, true), s.face(&[(q, true), (diameter, false)], pb, true)]
        }
        [a, b, c] => {
            let v = if a.cross(b).dot(c) > 0.0 { [a, b, c] } else { [b, a, c] };
            let arcs: Vec<u32> = (0..3).map(|i| s.arc(o, v[i] * R, v[(i + 1) % 3] * R, v[i].cross(v[(i + 1) % 3]))).collect();
            let lines: Vec<u32> = (0..3).map(|i| s.line(o, v[i] * R)).collect();
            let mut faces = vec![s.face(&[(arcs[0], true), (arcs[1], true), (arcs[2], true)], sphere, sense)];
            for i in 0..3 {
                let plane = s.plane(o, -v[(i + 2) % 3]);
                faces.push(s.face(&[(lines[(i + 1) % 3], true), (arcs[i], false), (lines[i], false)], plane, true));
            }
            faces
        }
        _ => unreachable!(),
    };
    s.file(&faces)
}

/// The cap x >= 3 of the ball.
fn cap(axis: Vec3, x: Vec3, sense: bool) -> String {
    let mut s = Step::default();
    let o = Vec3::new(0.0, 0.0, 0.0);
    let place = s.placement(o, axis, x);
    let sphere = s.add(format!("SPHERICAL_SURFACE('',#{place},{R})"));
    let c = Vec3::new(3.0, 0.0, 0.0);
    let start = Vec3::new(3.0, 0.0, 4.0);
    let rim = s.arc(c, start, start, unit(0, 1.0));
    let plane = s.plane(c, unit(0, -1.0));
    let faces = [s.face(&[(rim, true)], sphere, sense), s.face(&[(rim, false)], plane, true)];
    s.file(&faces)
}

/// Volume and centroid right, a clean validate, every face meshed and the mesh closed.
fn check(name: &str, text: &str, volume: f64, centre: Vec3) {
    let r = read_step(text).unwrap_or_else(|e| panic!("{name}: {e}"));
    let m = ck_topo::mass::mass_props(&r.body);
    assert!((m.volume - volume).abs() < 1e-6 * volume, "{name}: volume {} want {volume}", m.volume);
    assert!(m.com.dist(centre) < 1e-6 * R, "{name}: centre {:?} want {centre:?}", m.com);
    let issues = ck_check::validate(&r.body, 1e-6);
    assert!(issues.is_empty(), "{name}: {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
    let mesh = ck_tess::mesh::tessellate(&r.body).mesh;
    assert!(mesh.failed.is_empty(), "{name}: faces not meshed {:?}", mesh.failed);
    let faces = r.body.face_ids().count();
    assert!((0..faces as i32).all(|f| mesh.tri_face.contains(&f)), "{name}: a face has no triangles");
    // closed: every side of a triangle is used once each way
    let mut points: Vec<[f32; 3]> = vec![];
    let mut sides: HashMap<(usize, usize), i32> = HashMap::new();
    for t in mesh.positions.chunks(9) {
        let ids: Vec<usize> = t
            .chunks(3)
            .map(|p| {
                points.iter().position(|q| (0..3).all(|i| (p[i] - q[i]).abs() < 2e-4)).unwrap_or_else(|| {
                    points.push([p[0], p[1], p[2]]);
                    points.len() - 1
                })
            })
            .collect();
        for i in 0..3 {
            let (a, b) = (ids[i], ids[(i + 1) % 3]);
            if a != b {
                *sides.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            }
        }
    }
    let open = sides.values().filter(|&&c| c != 0).count();
    assert_eq!(open, 0, "{name}: open mesh sides");
}

fn frames() -> Vec<(Vec3, Vec3)> {
    let axes: Vec<Vec3> = (0..3).flat_map(|i| [unit(i, 1.0), unit(i, -1.0)]).collect();
    axes.iter().flat_map(|&z| axes.iter().filter(move |x| x.dot(z).abs() < 0.5).map(move |&x| (z, x))).collect()
}

/// Halves, quarters and eighths of a ball on every axis-aligned sphere frame. With `.F.` the loops and the face normal bound
/// the rest of the sphere (the shell then points inwards and is turned round as a whole): the ball less the portion.
#[test]
fn ball_portions_on_every_frame() {
    let ball = 4.0 / 3.0 * PI * R * R * R;
    let portions: [&[Vec3]; 5] = [
        &[unit(0, 1.0)],
        &[unit(1, 1.0), unit(2, 1.0)],
        &[unit(2, -1.0), unit(0, 1.0)],
        &[unit(0, 1.0), unit(1, 1.0), unit(2, 1.0)],
        &[unit(0, -1.0), unit(1, 1.0), unit(2, -1.0)],
    ];
    for (k, e) in portions.iter().enumerate() {
        let part = ball / f64::from(1 << e.len());
        let centre = e.iter().fold(Vec3::new(0.0, 0.0, 0.0), |s, &n| s + n) * (3.0 * R / 8.0);
        for (z, x) in frames() {
            for sense in [true, false] {
                let (volume, c) = if sense { (part, centre) } else { (ball - part, centre * (-part / (ball - part))) };
                check(&format!("portion {k} z {z:?} x {x:?} sense {sense}"), &wedge(e, z, x, sense), volume, c);
            }
        }
    }
}

/// A cap whose rim runs through a pole of the sphere frame.
#[test]
fn cap_with_a_pole_on_its_rim() {
    let ball = 4.0 / 3.0 * PI * R * R * R;
    let h = 2.0;
    let part = PI * h * h * (3.0 * R - h) / 3.0;
    let centre = unit(0, 3.0 * (2.0 * R - h) * (2.0 * R - h) / (4.0 * (3.0 * R - h)));
    let axis = Vec3::new(0.6, 0.8, 0.0);
    for x in [unit(2, 1.0), unit(2, -1.0), Vec3::new(0.8, -0.6, 0.0), Vec3::new(-0.8, 0.6, 0.0)] {
        for sense in [true, false] {
            let (volume, c) = if sense { (part, centre) } else { (ball - part, centre * (-part / (ball - part))) };
            check(&format!("cap x {x:?} sense {sense}"), &cap(axis, x, sense), volume, c);
        }
    }
}

/// Eighths of a ball on sphere frames tilted so that one side of the face is a meridian away from the poles: on either
/// half of its great circle, which the walk into (u, v) has to join to the sides next to it.
/// (Not here: that side lying on the frame's own seam, `x` = `across`, where the mesh is left open along it.)
#[test]
fn eighth_with_a_meridian_side() {
    let part = PI * R * R * R / 6.0;
    let e = [unit(0, 1.0), unit(1, 1.0), unit(2, 1.0)];
    let centre = (e[0] + e[1] + e[2]) * (3.0 * R / 8.0);
    for plane in 0..3 {
        for deg in [100.0_f64, 135.0, 170.0, 280.0, 315.0, 350.0] {
            let (s, c) = deg.to_radians().sin_cos();
            let (i, j) = ((plane + 1) % 3, (plane + 2) % 3);
            let z = unit(i, 1.0) * c + unit(j, 1.0) * s;
            let across = unit(i, 1.0) * -s + unit(j, 1.0) * c;
            for x in [-across, unit(plane, 1.0), unit(plane, -1.0)] {
                for equator in [None, Some((z, 1.0)), Some((z, -1.0))] {
                    let text = wedge_in(Step { equator, ..Step::default() }, &e, z, x, true);
                    check(&format!("plane {plane} at {deg} x {x:?} circle refs {equator:?}"), &text, part, centre);
                }
            }
        }
    }
}

/// The file's text with the frame of its sphere replaced.
fn on_frame(text: &str, z: Vec3, x: Vec3) -> String {
    let arg = |line: &str, k: usize| line.split_once('=').unwrap().1.split(['(', ')', ',']).filter(|s| s.starts_with('#')).nth(k).unwrap().to_string();
    let entity = |id: &str| text.lines().find(|l| l.starts_with(&format!("{id}="))).unwrap();
    let sphere = text.lines().find(|l| l.contains("=SPHERICAL_SURFACE(")).unwrap();
    let place = entity(&arg(sphere, 0));
    let mut out = text.to_string();
    for (k, d) in [(1, z), (2, x)] {
        let id = arg(place, k);
        out = out.replace(entity(&id), &format!("{id}=DIRECTION('',({:.15},{:.15},{:.15}));", d.x, d.y, d.z));
    }
    out
}

/// A whole ball written as one face with a seam used both ways, and a half ball whose face has a seam from its rim to a
/// pole and back. A seam bounds nothing: on any sphere frame the parts are the same.
#[test]
fn seamed_faces_on_every_frame() {
    let ball = include_str!("../../ck-wasm/tests/fixtures/tess_closed_region/ok_control_sphere_seam_only.step");
    let half = include_str!("../../ck-wasm/tests/fixtures/tess_closed_region/ok_control_hemisphere_seam.step");
    let v = 4.0 / 3.0 * PI * 1000.0;
    let tilted = [(Vec3::new(0.6, 0.8, 0.0), Vec3::new(0.0, 0.0, 1.0)), (Vec3::new(0.48, 0.6, 0.64), Vec3::new(0.8, 0.0, -0.6))];
    for (z, x) in frames().into_iter().chain(tilted) {
        check(&format!("ball z {z:?} x {x:?}"), &on_frame(ball, z, x), v, Vec3::new(0.0, 0.0, 0.0));
        check(&format!("half z {z:?} x {x:?}"), &on_frame(half, z, x), v / 2.0, Vec3::new(0.0, 0.0, 3.75));
    }
}

/// The part of the ball over a spherical polygon (great circle sides, counter clockwise seen from outside), with its
/// volume and centroid.
fn pyramid(mut s: Step, v: &[Vec3], axis: Vec3, x: Vec3) -> (String, f64, Vec3) {
    let o = Vec3::new(0.0, 0.0, 0.0);
    let place = s.placement(o, axis, x);
    let sphere = s.add(format!("SPHERICAL_SURFACE('',#{place},{R})"));
    let n = v.len();
    let arcs: Vec<u32> = (0..n).map(|i| s.arc(o, v[i] * R, v[(i + 1) % n] * R, v[i].cross(v[(i + 1) % n]).normalize())).collect();
    let lines: Vec<u32> = (0..n).map(|i| s.line(o, v[i] * R)).collect();
    let mut faces = vec![s.face(&arcs.iter().map(|&a| (a, true)).collect::<Vec<_>>(), sphere, true)];
    for i in 0..n {
        let plane = s.plane(o, -v[i].cross(v[(i + 1) % n]).normalize());
        faces.push(s.face(&[(lines[(i + 1) % n], true), (arcs[i], false), (lines[i], false)], plane, true));
    }
    let solid_angle: f64 = (1..n - 1)
        .map(|i| {
            let (a, b, c) = (v[0], v[i], v[i + 1]);
            2.0 * a.dot(b.cross(c)).atan2(1.0 + a.dot(b) + b.dot(c) + c.dot(a))
        })
        .sum();
    // the integral of the direction over the polygon: half the sum of each side's angle times its pole
    let moment = (0..n).fold(o, |m, i| {
        let (a, b) = (v[i], v[(i + 1) % n]);
        m + a.cross(b).normalize() * (0.5 * a.dot(b).acos())
    });
    (s.file(&faces), R * R * R * solid_angle / 3.0, moment * (0.75 * R / solid_angle))
}

/// A patch away from the poles with two meridian sides between slanted ones, on either half of the sphere frame and with
/// each circle's reference on either side: a meridian written past a pole has to join its neighbours.
#[test]
fn patch_with_meridian_sides() {
    let mut bad = vec![];
    for turn in [0.0_f64, 70.0, 180.0, 250.0] {
        let at = |u: f64, v: f64| {
            let ((su, cu), (sv, cv)) = ((u + turn).to_radians().sin_cos(), v.to_radians().sin_cos());
            Vec3::new(cv * cu, cv * su, sv)
        };
        let corners = [at(-30.0, -20.0), at(0.0, -35.0), at(30.0, -20.0), at(30.0, 20.0), at(0.0, 35.0), at(-30.0, 20.0)];
        for (equator, off_centre) in [None, Some((unit(2, 1.0), 1.0)), Some((unit(2, 1.0), -1.0))].into_iter().flat_map(|e| [0.0, 7e-7, 2e-6].map(|d| (e, d))) {
            let (text, volume, centre) = pyramid(Step { equator, off_centre, ..Step::default() }, &corners, unit(2, 1.0), unit(0, 1.0));
            let name = format!("turn {turn} circle refs {equator:?} off centre {off_centre}");
            if std::panic::catch_unwind(|| check(&name, &text, volume, centre)).is_err() {
                bad.push(name);
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
