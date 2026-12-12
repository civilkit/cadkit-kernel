//! A pipe whose end face lies on (or crosses) the face of a flange while the pipe's rim runs out past the flange's edge.
//!
//! Two pipes of OD 34 whose axes are 30 apart (so they overlap each other) stand on the outer face of a 60 x 60 flange
//! with corners of radius 8, 12 thick; each pipe reaches 2 past the flange's edge, so its rim crosses the flange's outline
//! where the end faces meet. `tilt` turns the pipes' axis in the plane xz: at 0 the end faces are coplanar with the
//! flange's face; at 7.2 degrees (an imported elbow whose start tangent was taken along its first chord) the end disc
//! crosses the flange's face along its diameter, so a thin wedge of each pipe lies inside the flange. Every case is built
//! as features (the regen and its boolean retries, as an app would) and checked against a volume computed independently
//! from the analytic shapes: the pipes' and the flange's own volumes and their overlap integrated over the pipes' end disc.
//!
//! The swept elbows failed (`booleanFailed`, openEdge round the flange's corner): the marched curve where a pipe's wall
//! crosses the flange's side face ended 1.6e-5 short of the rim, the exact rim point was added before its first sample
//! and the cubic through them rang, 9e-4 off the wall over the first millimetre, so that piece was trimmed away as Out
//! of the wall. Whether the march ends a hair short of the rim depends on the order the pipes were built, which is why
//! only one side of a mirrored part failed. The near end sample now moves onto the rim point instead.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

const R: f64 = 17.0;
const HALF_PITCH: f64 = 15.0;
const YC: f64 = 97.0;
const ZC: f64 = 283.4;
const FACE_OUT: f64 = -100.0;
const FACE_IN: f64 = -88.0;
const HALF: f64 = 30.0;
const CORNER: f64 = 8.0;
/// The tilt of the imported elbow's start (its first chord): cos 0.992093988, sin 0.125497086.
const TILT_IMPORTED: f64 = 0.125_828_862_621_355_2;

#[derive(Clone, Copy, Debug)]
enum Op {
    Union,
    Cut,
    Intersect,
}

#[derive(Clone, Copy, Debug)]
struct Case {
    /// The pipes' end discs at the flange's outer face (going away from the flange, length 60), or at its inner face
    /// (going through the flange, length 72).
    through: bool,
    /// Radians, the pipes' axis turned in the plane xz.
    tilt: f64,
    /// The pipes' start moved along +x (into the flange) by this much.
    dx: f64,
    /// The whole part mirrored in y (the pipes built outer first, as the mirrored side of a script would).
    mirror: bool,
    /// A rotation applied to the whole part (axis, degrees).
    rot: Option<([f64; 3], f64)>,
    op: Op,
    /// For a union: the flange first, the pipes joined to it.
    flange_first: bool,
    /// The pipes swept along the imported elbow (a spline through samples of an arc of radius ~58, its start tangent
    /// along the first chord) instead of extruded straight; `tilt` must then be [`TILT_IMPORTED`].
    sweep: bool,
}

/// The imported elbow's samples (x, z) for a pipe at y = 82 starting at x = -100.
const ELBOW: [(f64, f64); 10] = [
    (-100.0, 283.4),
    (-114.578746, 285.24417),
    (-128.239059, 290.660502),
    (-140.120366, 299.307776),
    (-149.474167, 310.641231),
    (-155.711191, 323.946882),
    (-158.438517, 338.386497),
    (-157.484329, 353.05041),
    (-152.908739, 367.014821),
    (-145.0, 379.4),
];

impl Case {
    fn touch(tilt: f64, dx: f64, op: Op) -> Case {
        Case { through: false, tilt, dx, mirror: false, rot: None, op, flange_first: false, sweep: false }
    }
    fn len(&self) -> f64 {
        if self.through {
            72.0
        } else {
            60.0
        }
    }
    fn rotate(&self, v: [f64; 3]) -> [f64; 3] {
        let Some((k, deg)) = self.rot else { return v };
        let n = (k[0] * k[0] + k[1] * k[1] + k[2] * k[2]).sqrt();
        let k = [k[0] / n, k[1] / n, k[2] / n];
        let (s, c) = deg.to_radians().sin_cos();
        let kv = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
        let x = [k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]];
        [0, 1, 2].map(|i| v[i] * c + x[i] * s + k[i] * kv * (1.0 - c))
    }
    fn plane(&self, id: &str, o: [f64; 3], x: [f64; 3], y: [f64; 3]) -> String {
        let (o, x, y) = (self.rotate(o), self.rotate(x), self.rotate(y));
        format!(r#"{{"type":"plane","id":"{id}","mode":"frame","origin":[{:?},{:?},{:?}],"xDir":[{:?},{:?},{:?}],"yDir":[{:?},{:?},{:?}]}}"#, o[0], o[1], o[2], x[0], x[1], x[2], y[0], y[1], y[2])
    }
    fn sign(&self) -> f64 {
        if self.mirror {
            -1.0
        } else {
            1.0
        }
    }
    /// Pipe `k` (0 the inner, at |y| 82; 1 the outer, at 112): plane, sketch and extrude.
    fn pipe(&self, k: usize, op: &str) -> Vec<String> {
        let y = self.sign() * (YC + if k == 0 { -HALF_PITCH } else { HALF_PITCH });
        let x0 = if self.through { FACE_IN } else { FACE_OUT } + self.dx;
        let (s, c) = self.tilt.sin_cos();
        // sketch x = (s, 0, c), sketch y = +y: the extrude runs along x x y = (-c, 0, s), away from the flange
        let p = format!("P{k}");
        let mut out = vec![
            self.plane(&p, [x0, y, ZC], [s, 0.0, c], [0.0, 1.0, 0.0]),
            format!(r#"{{"type":"sketch","id":"S{k}","plane":{{"kind":"feature","id":"{p}"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{R:?}}}],"constraints":[]}}"#),
        ];
        if self.sweep {
            assert!(!self.through && self.tilt == TILT_IMPORTED);
            // the start tangent: along the first chord (as imported), the profile plane square to it
            let q = |x: f64, z: f64| self.rotate([x + self.dx, y, z]);
            let mut pts: Vec<String> = ELBOW.iter().enumerate().map(|(i, &(x, z))| {
                let v = q(x, z);
                format!(r#"{{"id":"q{i}","x":{:?},"y":{:?},"z":{:?}}}"#, v[0], v[1], v[2])
            }).collect();
            let t = q(-99.007906, 283.274503);
            pts.push(format!(r#"{{"id":"t","x":{:?},"y":{:?},"z":{:?}}}"#, t[0], t[1], t[2]));
            let ids: Vec<String> = (0..ELBOW.len()).map(|i| format!("\"q{i}\"")).collect();
            out.push(format!(r#"{{"type":"sketch3d","id":"Q{k}","points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}]}},{{"type":"line","id":"e2","p1":"q0","p2":"t","construction":true}}],"constraints":[{{"type":"tangent","id":"k1","refs":["e1","e2"]}}]}}"#, pts.join(","), ids.join(",")));
            out.push(format!(r#"{{"type":"sweep","id":"E{k}","name":"pipe","op":"{op}","sketch":"S{k}","path":{{"kind":"sketch","id":"Q{k}"}}}}"#));
        } else {
            out.push(format!(r#"{{"type":"extrude","id":"E{k}","name":"pipe","op":"{op}","sketch":"S{k}","end":"blind","depth":{:?}}}"#, self.len()));
        }
        out
    }
    fn flange(&self, op: &str) -> Vec<String> {
        let y = self.sign() * YC;
        // sketch x = +z, sketch y = +y: the extrude runs along -x, from the inner face to the outer one
        let (a, r) = (HALF, CORNER);
        let pts = [
            ("p0", a - r, -a),
            ("p1", a, -a + r),
            ("p2", a, a - r),
            ("p3", a - r, a),
            ("p4", -a + r, a),
            ("p5", -a, a - r),
            ("p6", -a, -a + r),
            ("p7", -a + r, -a),
            ("c0", a - r, -a + r),
            ("c1", a - r, a - r),
            ("c2", -a + r, a - r),
            ("c3", -a + r, -a + r),
        ];
        let points: Vec<String> = pts.iter().map(|(id, x, y)| format!(r#"{{"id":"{id}","x":{x:?},"y":{y:?}}}"#)).collect();
        let ents = [
            r#"{"type":"arc","id":"e1","c":"c0","p1":"p0","p2":"p1"}"#,
            r#"{"type":"line","id":"e2","p1":"p1","p2":"p2"}"#,
            r#"{"type":"arc","id":"e3","c":"c1","p1":"p2","p2":"p3"}"#,
            r#"{"type":"line","id":"e4","p1":"p3","p2":"p4"}"#,
            r#"{"type":"arc","id":"e5","c":"c2","p1":"p4","p2":"p5"}"#,
            r#"{"type":"line","id":"e6","p1":"p5","p2":"p6"}"#,
            r#"{"type":"arc","id":"e7","c":"c3","p1":"p6","p2":"p7"}"#,
            r#"{"type":"line","id":"e8","p1":"p7","p2":"p0"}"#,
        ];
        vec![
            self.plane("PF", [FACE_IN, y, ZC], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
            format!(r#"{{"type":"sketch","id":"SF","plane":{{"kind":"feature","id":"PF"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, points.join(","), ents.join(",")),
            // (a cut or an intersect runs against the sketch normal: flipped, it fills the same slab)
            format!(r#"{{"type":"extrude","id":"EF","name":"flange","op":"{op}","sketch":"SF","end":"blind","depth":{:?},"flip":{}}}"#, FACE_IN - FACE_OUT, op != "add"),
        ]
    }
    fn doc(&self) -> String {
        let op = match self.op {
            Op::Union => "add",
            Op::Cut => "cut",
            Op::Intersect => "intersect",
        };
        // the script's order: the +y side builds the inner pipe first, its mirror the outer one first
        let order = if self.mirror { [1, 0] } else { [0, 1] };
        let mut fs = vec![];
        if self.flange_first {
            fs.extend(self.flange("add"));
            fs.extend(self.pipe(order[0], "add"));
            fs.extend(self.pipe(order[1], "add"));
        } else {
            fs.extend(self.pipe(order[0], "add"));
            fs.extend(self.pipe(order[1], "add"));
            fs.extend(self.flange(op));
        }
        format!(r#"{{"format":"ck-part","version":1,"name":"rim cross","features":[{}]}}"#, fs.join(","))
    }

    /// The volume of the pipes inside the flange, integrated over the pipes' end disc (lx along the sketch x, y across):
    /// a column of the pipe through the disc point (lx, y) runs along the axis (-c, 0, s) from x = x0 + s lx; its length
    /// inside the slab FACE_OUT <= x <= FACE_IN is piecewise linear in lx, integrated exactly between its breakpoints;
    /// columns at |y - 97| > 30 are outside the flange (every column stays within the straight part of the outline in z).
    fn overlap(&self) -> f64 {
        let (s, c) = self.tilt.sin_cos();
        let x0 = if self.through { FACE_IN } else { FACE_OUT } + self.dx;
        let l = self.len();
        let len = |lx: f64| -> f64 {
            let xd = x0 + s * lx;
            let hi = ((xd - FACE_OUT) / c).min(l);
            let lo = ((xd - FACE_IN) / c).max(0.0);
            (hi - lo).max(0.0)
        };
        let inner = |a: f64| -> f64 {
            let mut br = vec![-a, a];
            if s.abs() > 0.0 {
                for v in [FACE_OUT + c * l, FACE_OUT, FACE_IN, FACE_IN + c * l] {
                    let t = (v - x0) / s;
                    if t > -a && t < a {
                        br.push(t);
                    }
                }
            }
            br.sort_by(f64::total_cmp);
            br.windows(2).map(|w| 0.5 * (len(w[0]) + len(w[1])) * (w[1] - w[0])).sum()
        };
        let half_chord = |y: f64| -> f64 {
            [YC - HALF_PITCH, YC + HALF_PITCH].iter().map(|&cy| (R * R - (y - cy) * (y - cy)).max(0.0).sqrt()).fold(0.0, f64::max)
        };
        // Simpson on [67, 97] and [97, 127] (the half chord has a kink at 97, where the two discs' chords are equal)
        let simpson = |a: f64, b: f64| -> f64 {
            let n = 20_000;
            let h = (b - a) / n as f64;
            let f = |y: f64| inner(half_chord(y));
            let mut acc = f(a) + f(b);
            for i in 1..n {
                acc += f(a + i as f64 * h) * if i % 2 == 1 { 4.0 } else { 2.0 };
            }
            acc * h / 3.0
        };
        simpson(YC - HALF, YC) + simpson(YC, YC + HALF)
    }

    fn expected(&self) -> f64 {
        let lens = 2.0 * R * R * (HALF_PITCH / R).acos() - 2.0 * HALF_PITCH * (R * R - HALF_PITCH * HALF_PITCH).sqrt();
        let pipes = self.len() * (2.0 * std::f64::consts::PI * R * R - lens);
        let flange = (FACE_IN - FACE_OUT) * (4.0 * HALF * HALF - (4.0 - std::f64::consts::PI) * CORNER * CORNER);
        let ov = self.overlap();
        match self.op {
            Op::Union => pipes + flange - ov,
            Op::Cut => pipes - ov,
            Op::Intersect => ov,
        }
    }
}

/// With `CK_RIM_PROBE` set only [`probe_rim_case`] runs (its debug output is not interleaved with the others').
fn probing() -> bool {
    std::env::var("CK_RIM_PROBE").is_ok()
}

struct Built {
    errors: Vec<String>,
    volume: f64,
    issues: Vec<String>,
}

fn build(src: &str) -> Built {
    let part = Part::parse(src).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    let errors = r.errors.iter().map(|e| format!("{} {} {:?}", e.feature, e.error.code, e.error.describe())).collect();
    let (volume, issues) = match &br.body {
        Some(b) => (ck_topo::mass::mass_props(b).volume, ck_check::validate(b, 1e-6).iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect()),
        None => (0.0, vec![]),
    };
    Built { errors, volume, issues }
}

/// Builds the case and checks it; returns a line describing a failure.
fn check(c: &Case) -> Option<String> {
    let b = build(&c.doc());
    let want = c.expected();
    let tol = 2e-3 + 1e-7 * want.abs();
    if !b.errors.is_empty() || !b.issues.is_empty() || (b.volume - want).abs() > tol {
        Some(format!("{c:?}: errors {:?} issues {:?} volume {} want {want} (diff {:.3e})", b.errors, b.issues, b.volume, b.volume - want))
    } else {
        None
    }
}

fn run(cases: &[Case]) {
    let fails: Vec<String> = cases.iter().filter_map(check).collect();
    assert!(fails.is_empty(), "{} of {} cases fail:\n{}", fails.len(), cases.len(), fails.join("\n"));
}

#[test]
fn overlap_integral_matches_closed_forms() {
    if probing() {
        return;
    }
    // coplanar, through the flange: the overlap is the flange's 12 times the area of the two discs inside the outline
    // (the union of the discs less a circular segment 2 high on each side)
    let lens = 2.0 * R * R * (HALF_PITCH / R).acos() - 2.0 * HALF_PITCH * (R * R - HALF_PITCH * HALF_PITCH).sqrt();
    let seg = R * R * ((R - 2.0) / R).acos() - (R - 2.0) * (2.0 * R * 2.0 - 4.0_f64).sqrt();
    let area = 2.0 * std::f64::consts::PI * R * R - lens - 2.0 * seg;
    let c = Case { through: true, ..Case::touch(0.0, 0.0, Op::Intersect) };
    assert!((c.overlap() - 12.0 * area).abs() < 1e-6, "{} vs {}", c.overlap(), 12.0 * area);
    // touching: nothing inside
    assert!(Case::touch(0.0, 0.0, Op::Union).overlap().abs() < 1e-12);
    // tilted, touching, one whole disc inside the outline: the half-disc wedge (ungula) of 2/3 r^3 tan
    let t = 0.2_f64;
    let one = |y: f64| (R * R - y * y).max(0.0).sqrt();
    let n = 20_000;
    let h = 2.0 * R / n as f64;
    let w: f64 = (0..n).map(|i| one(-R + (i as f64 + 0.5) * h).powi(2) * 0.5 * t.tan() * h).sum();
    assert!((w - 2.0 / 3.0 * R.powi(3) * t.tan()).abs() < 1e-3, "{w}");
}

#[test]
fn coplanar_pipes_on_a_flange_with_the_rim_past_its_edge_join() {
    if probing() {
        return;
    }
    let mut cases = vec![];
    for dx in [0.0, 1e-9, -1e-9, 1e-6, -1e-6, 1e-4, -1e-4] {
        cases.push(Case::touch(0.0, dx, Op::Union));
        cases.push(Case { mirror: true, ..Case::touch(0.0, dx, Op::Union) });
        cases.push(Case { flange_first: true, ..Case::touch(0.0, dx, Op::Union) });
    }
    run(&cases);
}

#[test]
fn imported_tilted_pipes_on_a_flange_join_cut_and_intersect() {
    if probing() {
        return;
    }
    let mut cases = vec![];
    for op in [Op::Union, Op::Cut, Op::Intersect] {
        for dx in [0.0, 1e-9, -1e-9, 1e-6, -1e-6, 1e-4, -1e-4] {
            cases.push(Case::touch(TILT_IMPORTED, dx, op));
            cases.push(Case { mirror: true, ..Case::touch(TILT_IMPORTED, dx, op) });
        }
    }
    run(&cases);
}

#[test]
fn pipes_through_a_flange_with_coplanar_end_faces() {
    if probing() {
        return;
    }
    let mut cases = vec![];
    for op in [Op::Union, Op::Cut, Op::Intersect] {
        for tilt in [0.0, TILT_IMPORTED] {
            for dx in [0.0, 1e-9, -1e-6, 1e-4] {
                for mirror in [false, true] {
                    cases.push(Case { through: true, mirror, ..Case::touch(tilt, dx, op) });
                }
            }
        }
    }
    run(&cases);
}

/// End faces nearly coplanar: the pipes' axis turned by 1e-6 to 1e-3 rad, so the end disc crosses the flange's face
/// along its diameter with a wedge at most 17 tan(tilt) thick. The join builds at every angle; the cut and the common
/// part (a wedge 0.017 thick at 1e-3) build at 1e-3, and below it either build right or are refused, never wrong.
#[test]
fn nearly_coplanar_end_faces() {
    if probing() {
        return;
    }
    let mut cases = vec![];
    let mut either = vec![];
    for tilt in [1e-6, 1e-5, 1e-4, 1e-3, -1e-3, -1e-5] {
        for mirror in [false, true] {
            cases.push(Case { mirror, ..Case::touch(tilt, 0.0, Op::Union) });
            for op in [Op::Cut, Op::Intersect] {
                let c = Case { mirror, ..Case::touch(tilt, 0.0, op) };
                if tilt.abs() >= 1e-3 {
                    cases.push(c);
                } else {
                    either.push(c);
                }
            }
        }
    }
    run(&cases);
    let wrong: Vec<String> = either
        .iter()
        .filter_map(|c| {
            let b = build(&c.doc());
            let want = c.expected();
            let refused = !b.errors.is_empty() && b.errors.iter().all(|e| e.contains("booleanFailed") || e.contains("NoOverlap") || e.contains("NoEffect"));
            let right = b.errors.is_empty() && b.issues.is_empty() && (b.volume - want).abs() <= 2e-3 + 1e-7 * want;
            (!refused && !right).then(|| format!("{c:?}: errors {:?} issues {:?} volume {} want {want}", b.errors, b.issues, b.volume))
        })
        .collect();
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The imported elbows themselves (swept along a spline): no closed form for the pipes, so the three booleans are checked
/// against each other (union = pipes + flange - common, cut = pipes - common) and the common part against the straight
/// pipes' wedge, which it matches to the elbow's bend over the 2 mm the wedge is long.
#[test]
fn imported_elbows_on_a_flange_join_cut_and_intersect() {
    if probing() {
        return;
    }
    let mut fails = vec![];
    let flange = (FACE_IN - FACE_OUT) * (4.0 * HALF * HALF - (4.0 - std::f64::consts::PI) * CORNER * CORNER);
    for mirror in [false, true] {
        for dx in [0.0, 1e-9, -1e-6, 1e-4] {
            let c = Case { sweep: true, mirror, ..Case::touch(TILT_IMPORTED, dx, Op::Union) };
            let pipes = {
                let mut fs: Vec<String> = c.pipe(0, "add");
                fs.extend(c.pipe(1, "add"));
                build(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, fs.join(","))).volume
            };
            let got: Vec<Built> = [Op::Union, Op::Cut, Op::Intersect].iter().map(|&op| build(&Case { op, ..c }.doc())).collect();
            let common = got[2].volume;
            let ok = got.iter().all(|b| b.errors.is_empty() && b.issues.is_empty())
                // (the swept faces' volume integrals agree to ~1e-8 of the body)
                && (got[0].volume - (pipes + flange - common)).abs() < 1e-7 * pipes
                && (got[1].volume - (pipes - common)).abs() < 1e-7 * pipes
                && (common - c.overlap()).abs() < 0.05 * c.overlap();
            if !ok {
                fails.push(format!(
                    "mirror {mirror} dx {dx}: pipes {pipes} common {common} (straight wedge {}) union {} cut {}; errors {:?} issues {:?}",
                    c.overlap(),
                    got[0].volume,
                    got[1].volume,
                    got.iter().map(|b| &b.errors).collect::<Vec<_>>(),
                    got.iter().map(|b| &b.issues).collect::<Vec<_>>()
                ));
            }
        }
    }
    assert!(fails.is_empty(), "{}", fails.join("\n"));
}

#[test]
fn rim_cross_cases_rotated() {
    if probing() {
        return;
    }
    let mut cases = vec![];
    for rot in [([0.0, 0.0, 1.0], 90.0), ([1.0, 2.0, 3.0], 37.0), ([0.0, 1.0, 0.0], 180.0)] {
        for (tilt, through) in [(0.0, false), (TILT_IMPORTED, false), (0.0, true)] {
            for mirror in [false, true] {
                cases.push(Case { rot: Some(rot), through, mirror, ..Case::touch(tilt, 0.0, Op::Union) });
            }
        }
    }
    run(&cases);
}

/// `CK_RIM_PROBE=sweep|sweep-mirror|tilt|...`: build one case with `CK_BOOL_DBG` output (prints nothing without it).
#[test]
fn probe_rim_case() {
    let Ok(which) = std::env::var("CK_RIM_PROBE") else { return };
    let mirror = which.ends_with("-mirror");
    let c = match which.trim_end_matches("-mirror") {
        "sweep" => Case { sweep: true, mirror, ..Case::touch(TILT_IMPORTED, 0.0, Op::Union) },
        "tilt" => Case { mirror, ..Case::touch(TILT_IMPORTED, 0.0, Op::Union) },
        _ => Case { mirror, ..Case::touch(0.0, 0.0, Op::Union) },
    };
    eprintln!("PROBE doc {}", c.doc());
    let b = build(&c.doc());
    eprintln!("PROBE errors {:?} issues {:?} volume {} want {}", b.errors, b.issues, b.volume, c.expected());
}
