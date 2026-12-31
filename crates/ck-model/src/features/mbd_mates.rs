//! `mbdFromMates`: the open assembly's mates as the bodies and joints of the mechanism simulator (`mbdRun`, docs/mbd.md).
//! The rules and the reply are in docs/mbd-mates.md.
//!
//! Nothing is approximated. The parts that mates hold rigidly together (fastened, lock, or any set of mates between two parts
//! that leaves them no freedom) are one body. Between two bodies, the mates' own constraint records ([`Rec`], the ones the pose
//! solver meets) are differentiated at the assembled position; the motion they leave is a joint when it is exactly one of
//! mbdRun's: one turn about a fixed line (hinge), one slide without turning (slider), or every turn about one point (ball).
//! Each is checked at large finite motions too, so a freedom that exists only to first order is not taken for a joint.
//! Every other combination, and every mate with no joint (screw, an unsigned angle limit, ...), is listed in `unmapped` with
//! the reason.
//!
//! The mate kinds and the pose solver's own rules decide two things the records alone do not:
//! - a `hinge` turns and a `slide` slides, nothing else: their drive places the part completely, so a hinge without an axial
//!   stop is held along its axis and a slide is held from turning (on a closed loop the pose solver leaves those to the loop;
//!   the joint then carries a `note` saying what is held). A `slot` off a closed loop holds what its drive holds (the pin's turn
//!   and its slide along the pin); on one, only its records count, as in the pose solver;
//! - a driven `distance` or `angle` mate is a driver, not a constraint: its value is left free when it measures the joint's
//!   coordinate linearly (the app's drive takes its place), and is a constraint otherwise.

use super::mate::{comp_box, find_ref, mate_recs, rows, sub_body, Assembly, FaceIndexScope, MateRec, Rec, Row, Xf};
use super::mate_kinds::{self as mk, geo, recs_ext, Ext, G};
use super::motion::Runner;
use super::MateKind as K;
use ck_core::linalg::Vec3;
use ck_json::{Json, Obj};
use ck_topo::body::Body;

/// Kind of the joint a pair of bodies leaves.
#[derive(Debug, Clone, Copy)]
enum Free {
    Rigid,
    /// A turn about the line through `p` along unit `n`.
    Hinge { p: Vec3, n: Vec3 },
    /// A slide along unit `s`.
    Slider { s: Vec3 },
    /// Every turn about `p`.
    Ball { p: Vec3 },
    /// Anything else: `k` freedoms, `turns` of them turning.
    Other { k: usize, turns: usize, first_order: bool },
}

/// What a mate is to the export.
#[derive(Debug, Clone, PartialEq)]
enum Role {
    /// Its records hold the two parts (a hinge, slide, slot, revolute or slider is also a driver of its joint).
    Geometric,
    /// A driven `distance` or `angle`: its value row is free when it measures the joint's coordinate.
    ValueDriver,
    /// gear, rackPinion: a joint of its own after the joints it couples.
    Coupling,
    Limit,
    /// No joint at all, with the reason.
    Off(String),
}

struct Mt {
    id: String,
    kind: K,
    /// Nodes: a component index, or [`Ctx::ground`] for the world.
    mover: usize,
    target: usize,
    /// Faces whose part must be the mover's (`true`) or the target's.
    faces: Vec<(usize, bool)>,
    /// Records, mover side, with a flag for the value row of a [`Role::ValueDriver`].
    recs: Vec<(Rec, bool)>,
    /// Records of what the pose solver's drive holds when the mate is not on a closed loop.
    held: Vec<Rec>,
    role: Role,
    /// What the export holds that the pose solver leaves to a loop (see [`records`]).
    note: Option<String>,
}

#[derive(Debug, Clone)]
struct Joint {
    /// hinge, slider, ball, gear, rack
    ty: &'static str,
    /// Group roots ([`Ctx::ground`] = ground).
    a: usize,
    b: usize,
    at: Vec3,
    axis: Vec3,
    mate: String,
    mates: Vec<String>,
    /// `(mate, zero, scale)`: the joint's coordinate is `scale * (value - zero)`.
    drivers: Vec<(String, f64, f64)>,
    min: Option<f64>,
    max: Option<f64>,
    note: Option<String>,
    /// Its ends are set (a gear or rack depends on which is `a`).
    locked: bool,
    // gear / rack
    ja: usize,
    jb: usize,
    ratio: f64,
}

impl Joint {
    fn new(ty: &'static str, a: usize, b: usize, mate: &str) -> Joint {
        Joint { ty, a, b, at: Vec3::ZERO, axis: Vec3::ZERO, mate: mate.to_string(), mates: vec![mate.to_string()], drivers: vec![], min: None, max: None, note: None, locked: false, ja: 0, jb: 0, ratio: 0.0 }
    }
    /// The same joint with its ends swapped and its axis turned round: its coordinate is unchanged (a turn of `b` against `a`
    /// about `-axis` is the turn of `a` against `b` about `axis`; a slide likewise).
    fn flip(&mut self) {
        std::mem::swap(&mut self.a, &mut self.b);
        self.axis = -self.axis;
    }
}

struct Ctx<'a> {
    body: &'a Body,
    asm: &'a Assembly,
    ground: usize,
    up: Vec<usize>,
    /// Driver values at the assembled position, as `solvePoses` reports them.
    values: Vec<(String, f64)>,
    on_loop: Vec<bool>,
}

impl Ctx<'_> {
    fn root(&self, mut x: usize) -> usize {
        while self.up[x] != x {
            x = self.up[x];
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.root(a), self.root(b));
        if a != b {
            // the ground's root stays the ground
            let (lo, hi) = if b == self.ground || (a != self.ground && b < a) { (b, a) } else { (a, b) };
            self.up[hi] = lo;
        }
    }
    fn comp_of_face(&self, id: &str) -> Option<usize> {
        let f = find_ref(self.body, id)?;
        self.asm.components.iter().position(|c| c.owns_face(f))
    }
    fn value(&self, id: &str) -> Option<f64> {
        self.values.iter().find(|(m, _)| m == id).map(|v| v.1)
    }
    /// Box of the components of the groups `gs` (the ground's left out unless it is all there is).
    fn bbox(&self, gs: &[usize]) -> Option<(Vec3, Vec3)> {
        let mut out: Option<(Vec3, Vec3)> = None;
        for (k, c) in self.asm.components.iter().enumerate() {
            if !gs.contains(&self.root(k)) {
                continue;
            }
            if let Some((lo, hi)) = comp_box(self.body, &c.range) {
                out = Some(match out {
                    None => (lo, hi),
                    Some((a, b)) => (a.min(lo), b.max(hi)),
                });
            }
        }
        out
    }
}

fn v3(v: Vec3) -> Json {
    Json::Arr(vec![Json::Num(v.x), Json::Num(v.y), Json::Num(v.z)])
}
fn strs(v: &[String]) -> Json {
    Json::Arr(v.iter().map(|s| Json::Str(s.clone())).collect())
}
fn sgn(x: f64) -> f64 {
    if x < 0.0 {
        -1.0
    } else {
        1.0
    }
}
/// `v` with its largest component positive (a direction whose sign nothing else sets).
fn canonical(v: Vec3) -> Vec3 {
    let m = [v.x, v.y, v.z].into_iter().fold(0.0f64, |a, x| if x.abs() > a.abs() { x } else { a });
    if m < 0.0 {
        -v
    } else {
        v
    }
}
/// A face's direction: a plane's normal, a cylinder's or cone's axis.
fn gdir(g: G) -> Option<Vec3> {
    match g {
        G::Plane { n, .. } => Some(n),
        G::Cyl { d, .. } | G::Cone { d, .. } => Some(d),
        G::Sphere { .. } => None,
    }
}

fn is_angular(r: &Rec) -> bool {
    matches!(r, Rec::Dir { .. } | Rec::DirDot { .. })
}

/// The records of mate `m` for its mover, and the pose solver's held extras (see the module notes).
fn records(ctx: &Ctx, m: &MateRec, on_loop: bool) -> Result<(Vec<Rec>, Vec<Rec>, Option<String>), String> {
    let r = match m.ext {
        Some(_) => recs_ext(ctx.asm, ctx.body, m),
        None => mate_recs(ctx.body, m),
    }
    .map_err(|e| format!("its geometry cannot be read ({})", e.code))?;
    let (mut held, mut note) = (vec![], None);
    let e = m.ext.as_deref();
    let axis = |id: &str| match geo(ctx.body, id) {
        Some(G::Cyl { o, d, .. }) | Some(G::Cone { o, d }) => Some((o, d)),
        _ => None,
    };
    match m.kind {
        // a hinge turns about its axis and nothing else (its drive places the part completely); without an axial stop the
        // records leave the slide along the axis, which the pose solver holds off a closed loop and leaves to the loop on one
        K::Hinge if e.is_some_and(|e| e.m2.is_none() || e.t2.is_none()) => {
            if let Some((o, d)) = axis(&m.moving) {
                held.push(Rec::PtPlane { p: o, q: o, n: d, d: 0.0 });
                if on_loop {
                    note = Some(format!("{} has no axial stop and lies on a closed loop: the pose solver leaves its slide along the axis to the loop, here it is held where it is assembled", m.id));
                }
            }
        }
        // a slide moves along its axis without turning (likewise)
        K::Slide => {
            if let Some((_, d)) = axis(&m.moving) {
                let w = d.any_perp().normalize();
                held.push(Rec::Dir { a: w, b: w, s: 1.0 });
                if on_loop {
                    note = Some(format!("{} lies on a closed loop: the pose solver leaves its turn about the axis to the loop, here it is held", m.id));
                }
            }
        }
        // a slot off a closed loop: its drive moves the pin along the slot only; on a loop the pin turns and slides as the loop
        // takes it
        K::Slot if !on_loop => {
            if let Some((o, d)) = axis(&m.moving) {
                let w = d.any_perp().normalize();
                held.push(Rec::Dir { a: d, b: d, s: 1.0 });
                held.push(Rec::Dir { a: w, b: w, s: 1.0 });
                held.push(Rec::PtPlane { p: o, q: o, n: d, d: 0.0 });
            }
        }
        _ => {}
    }
    Ok((r, held, note))
}

fn mate_info(ctx: &Ctx, i: usize) -> Mt {
    let m = &ctx.asm.mates[i];
    let e = m.ext.as_deref();
    let n = ctx.asm.components.len();
    let node = |c: usize| if c >= n { ctx.ground } else { c };
    let mut role = Role::Geometric;
    let target = match e {
        Some(e) => Some(node(e.tc)),
        None => ctx.comp_of_face(&m.target),
    };
    let mut faces = vec![];
    if !m.kind.is_connector_joint() && m.kind != K::Lock {
        let side = |id: &Option<String>, mover: bool, faces: &mut Vec<(usize, bool)>, role: &mut Role| {
            if let Some(id) = id {
                match ctx.comp_of_face(id) {
                    Some(c) => faces.push((c, mover)),
                    None => *role = Role::Off(format!("its face {id} is on no part")),
                }
            }
        };
        side(&Some(m.moving.clone()), true, &mut faces, &mut role);
        side(&Some(m.target.clone()), false, &mut faces, &mut role);
        if let Some(e) = e {
            side(&e.m2, true, &mut faces, &mut role);
            side(&e.t2, false, &mut faces, &mut role);
            side(&e.c, false, &mut faces, &mut role);
        }
    }
    let Some(target) = target else {
        return Mt { id: m.id.clone(), kind: m.kind, mover: m.mover, target: m.mover, faces, recs: vec![], held: vec![], role: Role::Off("its target face is on no part".into()), note: None };
    };
    let kind_role = match m.kind {
        K::Gear | K::RackPinion => Role::Coupling,
        K::Limits => Role::Limit,
        K::Distance | K::Angle => Role::ValueDriver,
        K::Screw => Role::Off("mbdRun has no screw joint (a turn tied to a slide along the same axis)".into()),
        K::Unknown => Role::Off("its kind is not known".into()),
        _ => Role::Geometric,
    };
    if role == Role::Geometric {
        role = kind_role;
    }
    let (mut recs, mut held, mut note) = (vec![], vec![], None);
    if matches!(role, Role::Geometric | Role::ValueDriver) {
        match records(ctx, m, ctx.on_loop.get(i).copied().unwrap_or(true)) {
            Ok((r, h, nt)) => {
                note = nt;
                let value = |k: usize| match m.kind {
                    K::Angle => true,
                    // coincident-like: the normals (rows of the first record) and the distance (the second)
                    K::Distance => k == 1,
                    _ => false,
                };
                recs = r.into_iter().enumerate().map(|(k, r)| (r, value(k))).collect();
                held = h;
            }
            Err(why) => role = Role::Off(why),
        }
    }
    Mt { id: m.id.clone(), kind: m.kind, mover: m.mover, target, faces, recs, held, role, note }
}

/// A record with the side it moves: `+1` when its mover is in the joint's `a` group, `-1` in `b`.
type SideRec = (Rec, f64);

const IDENT: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// The motions the records leave group `a` against group `b`, as `(w, t)` twists about `c` (turn `w` rad, velocity `t` of the
/// point `c`), an orthonormal basis in the scaled coordinates (`w` times `l`).
fn null_space(recs: &[SideRec], c: Vec3, l: f64) -> Vec<(Vec3, Vec3)> {
    let mut jj = vec![vec![0.0; 6]; 6];
    for (r, s) in recs {
        let mut out: Vec<Row> = vec![];
        rows(r, &IDENT, Vec3::ZERO, c, &mut out);
        let k = if is_angular(r) { l } else { 1.0 };
        for row in out {
            let mut j = [0.0; 6];
            for i in 0..6 {
                j[i] = s * k * row.j[i] / if i < 3 { l } else { 1.0 };
            }
            for p in 0..6 {
                for q in 0..6 {
                    jj[p][q] += j[p] * j[q];
                }
            }
        }
    }
    let (ev, vecs) = mk::jacobi(&mut jj);
    let mx = ev.iter().cloned().fold(0.0f64, f64::max);
    (0..6)
        .filter(|&i| mx <= 0.0 || ev[i] <= 1e-10 * mx)
        .map(|i| (Vec3::new(vecs[0][i], vecs[1][i], vecs[2][i]) / l, Vec3::new(vecs[3][i], vecs[4][i], vecs[5][i])))
        .collect()
}

/// Rank of a set of directions (scaled to unit size by `l`).
fn rank3(ws: &[Vec3], l: f64) -> usize {
    let mut g = vec![vec![0.0; 3]; 3];
    for w in ws {
        let a = (*w * l).to_array();
        for p in 0..3 {
            for q in 0..3 {
                g[p][q] += a[p] * a[q];
            }
        }
    }
    let (ev, _) = mk::jacobi(&mut g);
    ev.iter().filter(|&&x| x > 1e-10).count()
}

/// Largest residual of the records, positional (mm) and angular, with group `a` moved by `xa` about `c` and group `b` by `xb`
/// (each `(rotation, translation)`, `p -> R (p - c) + c + t`).
fn residual(recs: &[SideRec], c: Vec3, xa: (&[f64; 9], Vec3), xb: (&[f64; 9], Vec3)) -> (f64, f64) {
    let (mut pos, mut ang) = (0.0f64, 0.0f64);
    for (r, s) in recs {
        let (rot, t) = if *s > 0.0 { xa } else { xb };
        let mut out = vec![];
        rows(r, rot, t, c, &mut out);
        let m = out.iter().fold(0.0f64, |a, x| a.max(x.r.abs()));
        if is_angular(r) {
            ang = ang.max(m);
        } else {
            pos = pos.max(m);
        }
    }
    (pos, ang)
}

/// What the records leave group `a` against group `b`: [`Free`], checked at large motions.
fn freedom(recs: &[SideRec], c: Vec3, l: f64) -> Free {
    let null = null_space(recs, c, l);
    let k = null.len();
    let turns = rank3(&null.iter().map(|v| v.0).collect::<Vec<_>>(), l);
    let (p0, a0) = residual(recs, c, (&IDENT, Vec3::ZERO), (&IDENT, Vec3::ZERO));
    let (tp, ta) = (1e-6 * l.max(1.0) + 10.0 * p0, 1e-8 + 10.0 * a0);
    let holds = |moves: &[(Xf, Xf)]| moves.iter().all(|(xa, xb)| {
        let ta_ = Vec3::new(xa.t[0], xa.t[1], xa.t[2]);
        let tb_ = Vec3::new(xb.t[0], xb.t[1], xb.t[2]);
        let (p, a) = residual(recs, c, (&xa.r, ta_), (&xb.r, tb_));
        p <= tp && a <= ta
    });
    // a rotation about the line (p, n) by `th`, as a motion about `c`: R (x - c) + c + t with t = (R - I)(c - p)
    let turn = |p: Vec3, n: Vec3, th: f64| {
        let x = Xf::rotation(n, th);
        let d = c - p;
        let t = x.vec(d) - d;
        Xf { r: x.r, t: [t.x, t.y, t.z] }
    };
    let slide = |s: Vec3| Xf { r: IDENT, t: [s.x, s.y, s.z] };
    let other = |first_order| Free::Other { k, turns, first_order };
    match k {
        0 => Free::Rigid,
        1 => {
            let (w, t) = null[0];
            if (w * l).len() < 1e-6 {
                let s = t.normalize();
                let moves: Vec<(Xf, Xf)> = [0.37, -0.37, 1.3, -1.3].iter().map(|f| (slide(s * (f * l)), slide(s * (-f * l)))).collect();
                return if holds(&moves) { Free::Slider { s } } else { other(true) };
            }
            let n = w.normalize();
            let pitch = w.dot(t) / w.len2();
            if pitch.abs() > 1e-6 * l.max(1.0) {
                return other(false);
            }
            let p = c + w.cross(t) / w.len2();
            let moves: Vec<(Xf, Xf)> = [37.0f64, -37.0, 125.0, -125.0, 180.0].iter().map(|d| (turn(p, n, d.to_radians()), turn(p, n, -d.to_radians()))).collect();
            if holds(&moves) {
                Free::Hinge { p, n }
            } else {
                other(true)
            }
        }
        3 if turns == 3 => {
            // t_i = d x w_i for one d (the turns are about one point c + d): least squares over the three
            let mut a = [[0.0f64; 3]; 3];
            let mut rhs = [0.0f64; 3];
            for (w, t) in &null {
                // d x w = -[w]x d: rows of M = -[w]x
                let m = [[0.0, w.z, -w.y], [-w.z, 0.0, w.x], [w.y, -w.x, 0.0]];
                let tv = [t.x, t.y, t.z];
                for i in 0..3 {
                    for j in 0..3 {
                        for k2 in 0..3 {
                            a[j][k2] += m[i][j] * m[i][k2];
                        }
                        rhs[j] += m[i][j] * tv[i];
                    }
                }
            }
            let Some(d) = solve3(a, rhs) else { return other(false) };
            let d = Vec3::from_array(d);
            if null.iter().any(|(w, t)| (d.cross(*w) - *t).len() > 1e-6) {
                return other(false);
            }
            let p = c + d;
            let mut moves = vec![];
            for ax in [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 1.0, 1.0).normalize()] {
                for deg in [40.0f64, -40.0] {
                    moves.push((turn(p, ax, deg.to_radians()), turn(p, ax, -deg.to_radians())));
                }
            }
            if holds(&moves) {
                Free::Ball { p }
            } else {
                other(true)
            }
        }
        _ => other(false),
    }
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: [[f64; 3]; 3]| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let d = det(a);
    let scale = a.iter().flatten().fold(0.0f64, |x, y| x.max(y.abs()));
    if d.abs() <= 1e-12 * scale.powi(3) || scale == 0.0 {
        return None;
    }
    let mut out = [0.0; 3];
    for k in 0..3 {
        let mut m = a;
        for i in 0..3 {
            m[i][k] = b[i];
        }
        out[k] = det(m) / d;
    }
    Some(out)
}

fn describe(k: usize, turns: usize, first_order: bool) -> String {
    if first_order {
        return format!("together they leave {k} freedom{} only at the assembled position (to first order); moved further, they do not hold", if k == 1 { "" } else { "s" });
    }
    let slides = k - turns.min(k);
    let name = match (turns, slides) {
        (1, 1) => " (a turn and a slide along one axis, as on a cylindrical joint)",
        (1, 0) => " (a turn tied to a slide, as a screw)",
        (1, 2) => " (a turn and two slides, as on a planar joint)",
        (0, 2) | (0, 3) => " (slides only)",
        (2, 0) => " (two turns, as a universal joint or a pin in a slot)",
        _ => "",
    };
    format!("together they leave {k} freedoms, {turns} turning and {slides} sliding{name}, which no mbdRun joint holds exactly")
}

/// How driver `m` measures the joint `free` of `a` against `b` (`side` +1 when the driver's mover is in `a`): `(zero, scale)`,
/// the joint's coordinate being `scale * (value - zero)`; `None` when it does not measure it linearly.
fn driver_map(ctx: &Ctx, m: &MateRec, free: Free, side: f64, l: f64) -> Option<(f64, f64)> {
    let e = m.ext.as_deref();
    let asm = ctx.asm;
    let on_line = |q: Vec3, p: Vec3, n: Vec3| {
        let d = q - p;
        (d - n * d.dot(n)).len() <= 1e-6 * l.max(1.0)
    };
    let parallel = |u: Vec3, n: Vec3| (u.dot(n).abs() - 1.0).abs() <= 1e-9;
    match (m.kind, free) {
        (K::Hinge, Free::Hinge { p, n }) => {
            let e = e?;
            let cr = e.creation?;
            let (q, u) = mk::cur_axis(&asm.components.get(e.tc)?.place, &cr.pt0, cr.ax_t);
            (parallel(u, n) && on_line(q, p, n)).then(|| (ctx.value(&m.id).unwrap_or(0.0), side * sgn(u.dot(n))))
        }
        (K::Revolute, Free::Hinge { p, n }) => {
            let (_, ft) = mk::joint_frames(asm, m)?;
            (parallel(ft.z, n) && on_line(ft.o, p, n)).then(|| (ctx.value(&m.id).unwrap_or(0.0), side * sgn(ft.z.dot(n))))
        }
        (K::Slide | K::Slot | K::Slider, Free::Slider { s }) => {
            let u = if m.kind == K::Slider {
                mk::joint_frames(asm, m)?.1.z
            } else {
                let e = e?;
                let cr = e.creation?;
                let dt = asm.components.get(e.tc)?.place.compose(&mk::inv(&cr.pt0));
                let d = if m.kind == K::Slide { cr.ax_t.1 } else { cr.ax_m.1.cross(cr.ax_t.1) };
                dt.vec(d).try_normalize()?
            };
            parallel(u, s).then(|| (ctx.value(&m.id).unwrap_or(0.0), side * sgn(u.dot(s))))
        }
        (K::Distance, Free::Slider { s }) => {
            let Some(G::Plane { n, .. }) = geo(ctx.body, &m.target) else { return None };
            let k = n.dot(s);
            (k.abs() > 1e-6).then(|| (m.distance, side / k))
        }
        (K::Angle, Free::Hinge { n, .. }) => {
            let (a, t) = (gdir(geo(ctx.body, &m.moving)?)?, gdir(geo(ctx.body, &m.target)?)?);
            if a.dot(n).abs() > 1e-7 || t.dot(n).abs() > 1e-7 {
                return None;
            }
            let phi = n.dot(t.cross(a)).atan2(t.dot(a));
            if phi.sin().abs() < 1e-6 {
                return None;
            }
            let k = side * sgn(phi) * if m.flip { -1.0 } else { 1.0 };
            Some((e?.angle?.to_degrees(), k))
        }
        _ => None,
    }
}

/// The joint's range (`min`, `max` in its coordinate) from a driver's own range `lo..hi` (`zero`, `scale` as [`driver_map`]).
fn mapped_range(lo: Option<f64>, hi: Option<f64>, zero: f64, scale: f64) -> (Option<f64>, Option<f64>) {
    let f = |v: Option<f64>| v.map(|v| scale * (v - zero));
    if scale >= 0.0 {
        (f(lo), f(hi))
    } else {
        (f(hi), f(lo))
    }
}

fn narrow(j: &mut Joint, lo: Option<f64>, hi: Option<f64>) {
    if let Some(l) = lo {
        j.min = Some(j.min.map_or(l, |m| m.max(l)));
    }
    if let Some(h) = hi {
        j.max = Some(j.max.map_or(h, |m| m.min(h)));
    }
}

/// A `limits` mate as a range of joint `j` (a hinge or slider between the limit's two groups); `Err` says why not.
fn limit_range(ctx: &Ctx, m: &MateRec, j: &Joint) -> Result<(Option<f64>, Option<f64>), String> {
    let e = m.ext.as_deref().ok_or("it has no extension")?;
    let side = if ctx.root(m.mover) == j.a { 1.0 } else { -1.0 };
    let b = ctx.body;
    let (v, a, t, _) = mk::measure(b, m, e).ok_or_else(|| "its faces cannot be measured".to_string())?;
    if e.of_angle {
        if j.ty != "hinge" {
            return Err("it limits an angle, and its parts are joined by a slider".into());
        }
        let u = mk::swing_axis(ctx.asm, b, m, e).ok_or_else(|| "it reads an unsigned angle (0 to 180): there is no hinge or revolute mate between its parts, or a face is not square to it".to_string())?;
        let (lo, hi) = mk::angle_window(e);
        let read = |a: Vec3, t: Vec3| mk::in_window(mk::swing_signed(u, a, t, a.dot(t).clamp(-1.0, 1.0).acos()), lo, hi);
        let r0 = read(a, t);
        // the reading after a small turn of the joint (the moving face turns with the mover's side)
        let dl = 1e-4;
        let x = Xf::rotation(j.axis, side * dl);
        let (a1, t1) = (x.vec(a), t);
        let k = (read(a1, t1) - r0) / dl;
        if (k.abs() - 1.0).abs() > 1e-3 {
            return Err("it does not read the hinge's angle one for one (a face is not square to the hinge)".into());
        }
        let k = k.signum();
        let f = |x: f64| (k * (x - r0)).to_degrees();
        Ok(if k > 0.0 { (Some(f(lo)), Some(f(hi))) } else { (Some(f(hi)), Some(f(lo))) })
    } else {
        if j.ty != "slider" {
            return Err("it limits a distance, and its parts are joined by a hinge".into());
        }
        // `v = n . (p - q)`, `n` the target's normal: the mover's side moving along the axis
        let k = side * t.dot(j.axis);
        if k.abs() < 1e-6 {
            return Err("its faces are not across the slider's axis".into());
        }
        let f = |x: Option<f64>| x.map(|x| (x - v) / k);
        Ok(if k > 0.0 { (f(e.min), f(e.max)) } else { (f(e.max), f(e.min)) })
    }
}

/// `densities`: `{componentId: kg/m^3}`.
fn densities(msg: &Json) -> Result<Vec<(String, f64)>, String> {
    match msg.get("densities") {
        None | Some(Json::Null) => Ok(vec![]),
        Some(Json::Obj(m)) => m
            .iter()
            .map(|(k, v)| match v.as_f64() {
                Some(d) if d.is_finite() && d > 0.0 => Ok((k.clone(), d)),
                _ => Err(format!("densities.{k} must be a positive number (kg/m^3)")),
            })
            .collect(),
        Some(_) => Err("densities must be an object {componentId: kg/m^3}".into()),
    }
}

/// The `mbdFromMates` reply.
pub fn reply(body: &Body, asm: &Assembly, msg: &Json) -> Json {
    match build(body, asm, msg) {
        Ok(j) => j,
        Err(e) => Obj::new().put("error", e.as_str()).build(),
    }
}

fn build(body: &Body, asm: &Assembly, msg: &Json) -> Result<Json, String> {
    let dens = densities(msg)?;
    let _ix = FaceIndexScope::open(body, None);
    let n = asm.components.len();
    let run = Runner::new(body, asm);
    let on_loop = super::motion::loop_mates(&run.br);
    let values = run.values();
    let mut ctx = Ctx { body, asm, ground: n, up: (0..=n).collect(), values, on_loop };
    for (k, c) in asm.components.iter().enumerate() {
        if c.fixed {
            ctx.union(k, n);
        }
    }
    let mts: Vec<Mt> = (0..asm.mates.len()).map(|i| mate_info(&ctx, i)).collect();
    let mut unmapped: Vec<(String, String)> = vec![];

    // pairs of groups and what their mates leave; groups held rigidly are merged until nothing changes
    struct Pair {
        a: usize,
        b: usize,
        mates: Vec<usize>,
        taint: Option<String>,
    }
    let pairs_of = |ctx: &Ctx| -> Vec<Pair> {
        let mut out: Vec<Pair> = vec![];
        for (i, mt) in mts.iter().enumerate() {
            if matches!(mt.role, Role::Coupling | Role::Limit) {
                continue;
            }
            let (gm, gt) = (ctx.root(mt.mover), ctx.root(mt.target));
            if gm == gt {
                continue;
            }
            let p = match out.iter_mut().position(|p| (p.a, p.b) == (gm, gt) || (p.a, p.b) == (gt, gm)) {
                Some(k) => &mut out[k],
                None => {
                    out.push(Pair { a: gm, b: gt, mates: vec![], taint: None });
                    out.last_mut().unwrap()
                }
            };
            p.mates.push(i);
            if p.taint.is_none() {
                if let Role::Off(why) = &mt.role {
                    p.taint = Some(format!("{} between the same parts has no joint ({why})", mt.id));
                } else if let Some((c, _)) = mt.faces.iter().find(|(c, mv)| ctx.root(*c) != if *mv { gm } else { gt }) {
                    p.taint = Some(format!("{} uses a face of {}, a part on neither side", mt.id, asm.components[*c].id));
                }
            }
        }
        out
    };
    // the records of a pair, sides from `a`; `free_values`: value drivers whose value row is left out
    let side_recs = |ctx: &Ctx, p: &Pair, free_values: &[usize]| -> Vec<SideRec> {
        let mut out = vec![];
        for &i in &p.mates {
            let mt = &mts[i];
            let s = if ctx.root(mt.mover) == p.a { 1.0 } else { -1.0 };
            for (r, is_value) in &mt.recs {
                if *is_value && free_values.contains(&i) {
                    continue;
                }
                out.push((*r, s));
            }
            out.extend(mt.held.iter().map(|r| (*r, s)));
        }
        out
    };
    let size = |ctx: &Ctx, p: &Pair| {
        let gs: Vec<usize> = [p.a, p.b].into_iter().filter(|&g| g != ctx.ground).collect();
        let (lo, hi) = ctx.bbox(&gs).or_else(|| ctx.bbox(&[p.a, p.b])).unwrap_or((Vec3::ZERO, Vec3::ZERO));
        ((lo + hi) * 0.5, ((hi - lo).len() * 0.5).max(1.0))
    };
    // a pair's freedom with as many value drivers left free as measure it: (free, the drivers left free)
    let classify = |ctx: &Ctx, p: &Pair| -> (Free, Vec<usize>) {
        let (c, l) = size(ctx, p);
        let mut free_values: Vec<usize> = p.mates.iter().copied().filter(|&i| mts[i].role == Role::ValueDriver).collect();
        loop {
            let f = freedom(&side_recs(ctx, p, &free_values), c, l);
            let bad = free_values.iter().position(|&i| {
                let side = if ctx.root(mts[i].mover) == p.a { 1.0 } else { -1.0 };
                driver_map(ctx, &asm.mates[i], f, side, l).is_none()
            });
            match bad {
                Some(k) => {
                    free_values.remove(k);
                }
                None => return (f, free_values),
            }
        }
    };
    let pairs = loop {
        let pairs = pairs_of(&ctx);
        let mut merged = false;
        for p in &pairs {
            if p.taint.is_some() {
                continue;
            }
            if let (Free::Rigid, _) = classify(&ctx, p) {
                ctx.union(p.a, p.b);
                merged = true;
            }
        }
        if !merged {
            break pairs;
        }
    };

    // joints between groups
    let mut joints: Vec<Joint> = vec![];
    for p in &pairs {
        let ids: Vec<String> = p.mates.iter().map(|&i| mts[i].id.clone()).collect();
        if let Some(why) = &p.taint {
            for id in &ids {
                unmapped.push((id.clone(), format!("the parts it joins are not exported as a joint: {why}")));
            }
            continue;
        }
        let (free, free_values) = classify(&ctx, p);
        let (c, l) = size(&ctx, p);
        let ty = match free {
            Free::Hinge { .. } => "hinge",
            Free::Slider { .. } => "slider",
            Free::Ball { .. } => "ball",
            Free::Rigid => continue,
            Free::Other { k, turns, first_order } => {
                let why = describe(k, turns, first_order);
                let list = ids.join(", ");
                for id in &ids {
                    unmapped.push((id.clone(), format!("the mates between these parts ({list}): {why}")));
                }
                continue;
            }
        };
        // drivers: the hinge, slide, slot, revolute and slider mates of the pair, and the value drivers left free
        let mut drivers: Vec<(usize, f64, f64)> = vec![];
        for &i in &p.mates {
            let mt = &mts[i];
            let self_driver = matches!(mt.kind, K::Hinge | K::Revolute | K::Slide | K::Slot | K::Slider);
            if !(self_driver || free_values.contains(&i)) {
                continue;
            }
            let side = if ctx.root(mt.mover) == p.a { 1.0 } else { -1.0 };
            if let Some((zero, scale)) = driver_map(&ctx, &asm.mates[i], free, side, l) {
                drivers.push((i, zero, scale));
            }
        }
        let mut j = Joint::new(ty, p.a, p.b, &mts[drivers.first().map_or(p.mates[0], |d| d.0)].id);
        j.mates = ids.clone();
        let notes: Vec<&str> = p.mates.iter().filter_map(|&i| mts[i].note.as_deref()).collect();
        if !notes.is_empty() {
            j.note = Some(notes.join("; "));
        }
        match free {
            Free::Hinge { p: on, n } => {
                // the axis the first hinge-like driver grows about (scale +1), else a fixed sign
                let (n, s) = match drivers.first() {
                    Some(d) => (n * sgn(d.2), sgn(d.2)),
                    None => (canonical(n), sgn(canonical(n).dot(n))),
                };
                drivers.iter_mut().for_each(|d| d.2 *= s);
                j.axis = n;
                // the point of the axis nearest the pair's centre
                j.at = on + n * (c - on).dot(n);
            }
            Free::Slider { s } => {
                let (s, k) = match drivers.first() {
                    Some(d) => (s * sgn(d.2), sgn(d.2)),
                    None => (canonical(s), sgn(canonical(s).dot(s))),
                };
                drivers.iter_mut().for_each(|d| d.2 *= k);
                j.axis = s;
                j.at = ctx.bbox(&[p.a]).map_or(c, |(lo, hi)| (lo + hi) * 0.5);
            }
            Free::Ball { p: at } => j.at = at,
            _ => {}
        }
        for &(i, zero, scale) in &drivers {
            let m = &asm.mates[i];
            j.drivers.push((m.id.clone(), zero, scale));
            if let Some((lo, hi)) = mk::drive_range(m) {
                let (lo, hi) = mapped_range(lo, hi, zero, scale);
                narrow(&mut j, lo, hi);
            }
        }
        // a joint on the ground has the ground as `b`
        if j.a == ctx.ground {
            j.flip();
        }
        joints.push(j);
    }
    let n_pair_joints = joints.len();

    // limits, couplings, couples
    let group_joint = |ctx: &Ctx, joints: &[Joint], x: usize, y: usize| -> Option<usize> {
        let (x, y) = (ctx.root(x), ctx.root(y));
        joints[..n_pair_joints].iter().position(|j| (j.a, j.b) == (x, y) || (j.a, j.b) == (y, x))
    };
    let mut body_extra: Vec<usize> = vec![];
    for (i, mt) in mts.iter().enumerate() {
        let m = &asm.mates[i];
        if let (Role::Off(why), true) = (&mt.role, mt.mover == mt.target) {
            unmapped.push((mt.id.clone(), why.clone()));
            continue;
        }
        if ctx.root(mt.mover) == ctx.root(mt.target) {
            body_extra.push(i);
            continue;
        }
        match mt.role {
            Role::Limit => {
                let Some(k) = group_joint(&ctx, &joints, mt.mover, mt.target) else {
                    unmapped.push((mt.id.clone(), "its parts are not joined by one hinge or slider".into()));
                    continue;
                };
                match limit_range(&ctx, m, &joints[k]) {
                    Ok((lo, hi)) => {
                        narrow(&mut joints[k], lo, hi);
                        joints[k].mates.push(mt.id.clone());
                    }
                    Err(why) => unmapped.push((mt.id.clone(), why)),
                }
            }
            Role::Coupling => match coupling(&ctx, m, &mut joints, n_pair_joints) {
                Ok(j) => joints.push(j),
                Err(why) => unmapped.push((mt.id.clone(), why)),
            },
            _ => {}
        }
    }
    for c in &asm.couples {
        match couple_joint(c, &mut joints, n_pair_joints) {
            Ok(j) => joints.push(j),
            Err(why) => unmapped.push((c.id.clone(), why)),
        }
    }
    for s in &asm.stretches {
        unmapped.push((s.id.clone(), "a stretch only changes how a part is drawn; it holds nothing".into()));
    }
    for (id, with, _) in &asm.conflicts {
        let w = if with.is_empty() { String::new() } else { format!(" (against {})", with.join(", ")) };
        unmapped.push((id.clone(), format!("the document rejected it at rebuild{w}, so the pose solver leaves it out too")));
    }

    // bodies: the groups other than the ground, in the order of their first component
    let mut roots: Vec<usize> = vec![];
    for k in 0..n {
        let r = ctx.root(k);
        if r != ctx.ground && !roots.contains(&r) {
            roots.push(r);
        }
    }
    let index = |g: usize| -> Json {
        match roots.iter().position(|&r| r == g) {
            Some(i) => Json::Num(i as f64),
            None => Json::Null,
        }
    };
    let inside = |g: usize| -> Vec<String> {
        body_extra.iter().filter(|&&i| ctx.root(mts[i].mover) == g).map(|&i| mts[i].id.clone()).collect::<Vec<_>>()
    };
    let mut bodies = vec![];
    for &g in &roots {
        let comps: Vec<usize> = (0..n).filter(|&k| ctx.root(k) == g).collect();
        let ids: Vec<String> = comps.iter().map(|&k| asm.components[k].id.clone()).collect();
        let (lo, hi) = ctx.bbox(&[g]).unwrap_or((Vec3::ZERO, Vec3::ZERO));
        let mut o = Obj::new().put("name", ids.join("+")).put("components", strs(&ids)).put("mates", strs(&inside(g))).put("origin", v3((lo + hi) * 0.5));
        let ds: Vec<f64> = ids.iter().filter_map(|id| dens.iter().find(|(c, _)| c == id).map(|d| d.1)).collect();
        if !dens.is_empty() && ds.len() == ids.len() {
            let mut acc: Option<ck_topo::mass::Moments> = None;
            for (&k, d) in comps.iter().zip(&ds) {
                let sb = sub_body(body, &asm.components[k].range);
                let ms = ck_topo::mass::lump_moments(&sb);
                for m in ms {
                    // mm^3 x kg/m^3 x 1e-9 = kg
                    let w = m.scaled(d * 1e-9);
                    acc = Some(match acc {
                        None => w,
                        Some(a) => a.add(&w),
                    });
                }
            }
            if let Some(a) = acc.filter(|a| a.volume > 0.0) {
                let t = a.inertia();
                o = o.put("mass", a.volume).put("centre", v3(a.com())).put("inertia", Json::Arr([t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]].into_iter().map(Json::Num).collect()));
            }
        }
        bodies.push(o.build());
    }
    let ground: Vec<String> = (0..n).filter(|&k| ctx.root(k) == ctx.root(ctx.ground)).map(|k| asm.components[k].id.clone()).collect();
    let ground_mates = inside(ctx.root(ctx.ground));
    let jj: Vec<Json> = joints
        .iter()
        .map(|j| {
            let mut o = Obj::new().put("type", j.ty);
            match j.ty {
                "gear" => o = o.put("jointA", j.ja as f64).put("jointB", j.jb as f64).put("ratio", j.ratio),
                "rack" => o = o.put("pinion", j.ja as f64).put("slider", j.jb as f64).put("at", v3(j.at)),
                _ => {
                    o = o.put("a", index(j.a)).put("b", index(j.b)).put("at", v3(j.at));
                    if j.ty != "ball" {
                        o = o.put("axis", v3(j.axis));
                    }
                }
            }
            o = o.put("mate", j.mate.as_str()).put("mates", strs(&j.mates));
            if !j.drivers.is_empty() {
                o = o.put("drivers", Json::Arr(j.drivers.iter().map(|(m, z, s)| Obj::new().put("mate", m.as_str()).put("zero", *z).put("scale", *s).build()).collect()));
            }
            if let Some(v) = j.min {
                o = o.put("min", v);
            }
            if let Some(v) = j.max {
                o = o.put("max", v);
            }
            if let Some(nt) = &j.note {
                o = o.put("note", nt.as_str());
            }
            o.build()
        })
        .collect();
    let mut notes = vec![];
    if ground.is_empty() {
        notes.push(Json::Str("nothing is fixed: the ground is empty and the bodies are joined only to each other".into()));
    }
    Ok(Obj::new()
        .put("ground", strs(&ground))
        .put("groundMates", strs(&ground_mates))
        .put("bodies", Json::Arr(bodies))
        .put("joints", Json::Arr(jj))
        .put("unmapped", Json::Arr(unmapped.iter().map(|(m, r)| Obj::new().put("mate", m.as_str()).put("reason", r.as_str()).build()).collect()))
        .put("notes", Json::Arr(notes))
        .build())
}

/// Orients joints `x` and `y` (both between groups) so that they share their `b` and differ in `a` (`carrier`: that `b` must
/// be it). `Err` when they cannot.
fn share_b(joints: &mut [Joint], x: usize, y: usize, carrier: Option<usize>) -> Result<(), String> {
    let ends = |j: &Joint| [j.a, j.b];
    let common: Vec<usize> = ends(&joints[x]).into_iter().filter(|e| ends(&joints[y]).contains(e)).collect();
    let c = match (common.as_slice(), carrier) {
        ([c], None) => *c,
        ([c], Some(k)) if *c == k => *c,
        _ => return Err("the two joints it couples do not turn on one common part".into()),
    };
    for k in [x, y] {
        if joints[k].b != c {
            if joints[k].locked {
                return Err("a joint it couples is already set the other way round by another coupling".into());
            }
            joints[k].flip();
        }
    }
    joints[x].locked = true;
    joints[y].locked = true;
    Ok(())
}

/// The hinge (or slider, `slide`) joint between part `c`'s group and the ground along `ax` (a point and direction).
fn wheel_joint(ctx: &Ctx, joints: &[Joint], n_pair: usize, c: usize, ax: (Vec3, Vec3), slide: bool) -> Option<usize> {
    let g = ctx.root(c);
    if g == ctx.root(ctx.ground) {
        return None;
    }
    joints[..n_pair].iter().position(|j| {
        let ends_ok = (j.a == g && j.b == ctx.ground) || (j.b == g && j.a == ctx.ground);
        let ty_ok = j.ty == if slide { "slider" } else { "hinge" };
        let par = (j.axis.dot(ax.1).abs() - 1.0).abs() <= 1e-9;
        let line = slide || {
            let d = ax.0 - j.at;
            (d - j.axis * d.dot(j.axis)).len() <= 1e-6 * (1.0 + j.at.len())
        };
        ends_ok && ty_ok && par && line
    })
}

/// A `gear` or `rackPinion` mate as an mbdRun gear or rack joint on the joints of its two parts.
fn coupling(ctx: &Ctx, m: &MateRec, joints: &mut [Joint], n_pair: usize) -> Result<Joint, String> {
    let e: &Ext = m.ext.as_deref().ok_or("it has no extension")?;
    let cr = e.creation.ok_or("it has no creation pose (its parts were never solved with it)")?;
    if e.tc >= ctx.asm.components.len() {
        return Err("its driving part is not a part".into());
    }
    let place = |c: usize| ctx.asm.components[c].place;
    // driver `tc` (its axis as it is now), follower `mover`
    let ax_t = mk::cur_axis(&place(e.tc), &cr.pt0, cr.ax_t);
    let ax_m = mk::cur_axis(&place(m.mover), &cr.pm0, cr.ax_m);
    let ground_only = "the document's gear and rack relate the parts' turns and slides in space, mbdRun's relate them on their common part, the same only when that part is the ground: here a wheel does not turn on the ground by one hinge";
    let jt = wheel_joint(ctx, joints, n_pair, e.tc, ax_t, false).ok_or(ground_only)?;
    match m.kind {
        K::Gear => {
            let jm = wheel_joint(ctx, joints, n_pair, m.mover, ax_m, false).ok_or(ground_only)?;
            share_b(joints, jt, jm, Some(ctx.ground))?;
            // follower's turn about its axis = k x driver's turn about its own (the pose solver's `couple`)
            let ds = sgn(cr.ax_t.1.dot(cr.ax_m.1));
            let k = if m.flip { 1.0 } else { -1.0 } * ds / e.ratio;
            let ratio = sgn(joints[jm].axis.dot(ax_m.1)) * k * sgn(joints[jt].axis.dot(ax_t.1));
            let mut j = Joint::new("gear", ctx.ground, ctx.ground, &m.id);
            (j.ja, j.jb, j.ratio) = (jt, jm, ratio);
            Ok(j)
        }
        _ => {
            if e.swapped {
                return Err("its rack is the driving side".into());
            }
            let u = mk::geo_dir_body(ctx.body, &m.moving, e).ok_or("its rack has no direction")?;
            let js = wheel_joint(ctx, joints, n_pair, m.mover, (Vec3::ZERO, u), true).ok_or(ground_only)?;
            share_b(joints, jt, js, Some(ctx.ground))?;
            // the rack's travel along `u` = k x the pinion's turn about its axis (rad)
            let k = if m.flip { -1.0 } else { 1.0 } * e.radius;
            let (n, s) = (joints[jt].axis, joints[js].axis);
            let kk = sgn(s.dot(u)) * k * sgn(n.dot(ax_t.1));
            rack_joint(&m.id, jt, js, joints[jt].at, n, s, kk)
        }
    }
}

/// An mbdRun rack: the slider's travel is `k` (mm per radian) times the pinion's angle; the teeth at the point whose motion
/// along the slider gives that.
fn rack_joint(id: &str, pinion: usize, slider: usize, p: Vec3, n: Vec3, s: Vec3, k: f64) -> Result<Joint, String> {
    let w = s.cross(n);
    if s.dot(n).abs() > 1e-9 || w.len() < 1e-9 {
        return Err("the rack does not slide square to the pinion's axis".into());
    }
    if k.abs() < 1e-9 {
        return Err("its radius is zero".into());
    }
    let mut j = Joint::new("rack", 0, 0, id);
    (j.ja, j.jb) = (pinion, slider);
    j.at = p + w.normalize() * k;
    Ok(j)
}

/// A `couple` mate (a driver's value tied to another's) as an mbdRun gear (two hinges) or rack (a hinge and a slider).
fn couple_joint(c: &super::mate::CoupleRec, joints: &mut [Joint], n_pair: usize) -> Result<Joint, String> {
    if c.table.is_some() {
        return Err("it follows a table, and mbdRun couples joints only by a fixed ratio".into());
    }
    let find = |id: &str| joints[..n_pair].iter().enumerate().find_map(|(k, j)| j.drivers.iter().find(|d| d.0 == id).map(|d| (k, d.1, d.2)));
    let (Some((jl, zl, sl)), Some((jf, zf, sf))) = (find(&c.leader), find(&c.follower)) else {
        return Err("a driver it ties is not the driver of an exported hinge or slider".into());
    };
    if (zf - (c.ratio * zl + c.offset)).abs() > 1e-6 * (1.0 + zf.abs()) {
        return Err(format!("at the assembled position {} is {zf}, not the {} the couple gives for {} at {zl}", c.follower, c.ratio * zl + c.offset, c.leader));
    }
    // follower's coordinate per unit of the leader's
    let r = c.ratio * sf / sl;
    let (tl, tf) = (joints[jl].ty, joints[jf].ty);
    match (tl, tf) {
        ("hinge", "hinge") => {
            share_b(joints, jl, jf, None)?;
            let mut j = Joint::new("gear", 0, 0, &c.id);
            (j.ja, j.jb, j.ratio) = (jl, jf, r);
            Ok(j)
        }
        ("hinge", "slider") | ("slider", "hinge") => {
            let (jp, js) = if tl == "hinge" { (jl, jf) } else { (jf, jl) };
            share_b(joints, jp, js, None)?;
            // travel (mm) per radian of the pinion
            let k = if tl == "hinge" { r * 180.0 / std::f64::consts::PI } else {
                if r.abs() < 1e-12 {
                    return Err("its ratio is zero".into());
                }
                180.0 / std::f64::consts::PI / r
            };
            rack_joint(&c.id, jp, js, joints[jp].at, joints[jp].axis, joints[js].axis, k)
        }
        _ => Err("it ties two slides, and mbdRun has no joint that couples two sliders".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(p: Vec3) -> Vec<SideRec> {
        [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].into_iter().map(|n| (Rec::PtPlane { p, q: p, n, d: 0.0 }, 1.0)).collect()
    }

    #[test]
    fn a_point_held_on_a_point_is_a_ball_there() {
        let p = Vec3::new(30.0, -4.0, 12.0);
        match freedom(&pt(p), Vec3::new(5.0, 5.0, 5.0), 50.0) {
            Free::Ball { p: q } => assert!((q - p).len() < 1e-9, "{q:?}"),
            f => panic!("{f:?}"),
        }
        // seen from the other side (the record's mover in b) it is the same ball
        let back: Vec<SideRec> = pt(p).into_iter().map(|(r, _)| (r, -1.0)).collect();
        assert!(matches!(freedom(&back, Vec3::ZERO, 50.0), Free::Ball { .. }));
    }

    #[test]
    fn an_axis_on_a_line_is_cylindrical_and_a_stop_makes_it_a_hinge() {
        let (p, u) = (Vec3::new(10.0, 20.0, 0.0), Vec3::new(0.0, 0.6, 0.8));
        let mut r: Vec<SideRec> = vec![(Rec::Dir { a: u, b: u, s: 1.0 }, 1.0), (Rec::PtLine { p, q: p, u }, 1.0)];
        assert!(matches!(freedom(&r, Vec3::ZERO, 40.0), Free::Other { k: 2, turns: 1, first_order: false }));
        r.push((Rec::PtPlane { p, q: p, n: u, d: 0.0 }, -1.0));
        match freedom(&r, Vec3::ZERO, 40.0) {
            Free::Hinge { p: on, n } => {
                assert!((n.dot(u).abs() - 1.0).abs() < 1e-12);
                let d = on - p;
                assert!((d - u * d.dot(u)).len() < 1e-9, "{on:?} is on the axis");
            }
            f => panic!("{f:?}"),
        }
    }

    #[test]
    fn a_plane_on_a_plane_held_from_turning_is_not_a_slider() {
        // two slides left: no joint
        let n = Vec3::new(0.0, 0.0, 1.0);
        let w = Vec3::new(1.0, 0.0, 0.0);
        let r: Vec<SideRec> = vec![(Rec::Dir { a: n, b: n, s: 1.0 }, 1.0), (Rec::Dir { a: w, b: w, s: 1.0 }, 1.0), (Rec::PtPlane { p: Vec3::ZERO, q: Vec3::ZERO, n, d: 0.0 }, 1.0)];
        assert!(matches!(freedom(&r, Vec3::ZERO, 10.0), Free::Other { k: 2, turns: 0, .. }));
        // and with one more wall, it is
        let mut r = r;
        r.push((Rec::PtPlane { p: Vec3::ZERO, q: Vec3::ZERO, n: Vec3::new(0.0, 1.0, 0.0), d: 0.0 }, 1.0));
        match freedom(&r, Vec3::ZERO, 10.0) {
            Free::Slider { s } => assert!((s.x.abs() - 1.0).abs() < 1e-12),
            f => panic!("{f:?}"),
        }
    }
}
