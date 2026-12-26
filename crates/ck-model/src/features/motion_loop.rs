//! Closed kinematic loops in motion studies: the components of a loop solved together, and the check every returned pose passes.
//!
//! The motion solver ([`super::mate::solve_all`] in soft mode) moves one component at a time against its frozen neighbours
//! (Gauss-Seidel). Around a closed loop (a slider-crank: crank, rod, piston, ground) that cannot work well: each component's
//! least-squares step sees the others frozen in the old pose, so it shares the loop's misfit out between its own mates, and the
//! angular rows of that least squares are unitless (radians) while the positional rows are millimetres, so a part prefers to
//! tilt off its axis (cheap) rather than move along the mechanism (dear). The pass settles on a placement where no single
//! component can improve, with the piston off its bore and tilted, and the pose is refused (`mateConflict`), or it burns the
//! whole move budget.
//!
//! [`solve_loops`] finds the components that lie on a closed loop of mates (fixed and frozen ones count as one ground) and moves
//! them together: Levenberg-Marquardt over all their poses at once, on the residual of every mate between them (positional rows
//! in mm, angular rows times the scene length, so both weigh alike), from the previous pose (warm start). The damped steps have
//! no part along a motion the mates leave free, so free slides do not wander. When it converges the loop is closed to well
//! below [`POS_TOL`]; the components off the loops are then placed by the Gauss-Seidel pass as before. When it does not
//! converge the pose is refused, naming the mates with the largest misfit. An assembly without a closed loop never comes here.
//!
//! [`move_sides`] places the parts of a driven connector joint directly, without a solve, where one side of it can move as a body.
//!
//! [`verify`] is the independent check of a pose before it is returned: every mate's records evaluated afresh from the placed
//! body, positional misfit at most [`POS_TOL`] mm and angular misfit at most [`ANG_TOL`] radians, and no `limits` mate or joint
//! range passed.

use super::mate::{comp_box, mate_recs, rows, Rec, Row, Xf, MATE_CONFLICT};
use super::mate_kinds::{axis_rot, joint_frames, limit_violation, recs_ext};
use super::{Brep, MateKind as K};
use crate::regen::FeatureError;
use ck_core::linalg::Vec3;
use ck_json::Json;

/// Largest positional misfit of a mate in a returned pose (mm).
pub const POS_TOL: f64 = 1e-6;
/// Largest angular misfit of a mate in a returned pose (radians).
pub const ANG_TOL: f64 = 1e-8;

/// Iterations of the joint solve.
const MAX_IT: usize = 80;
/// Joint solve iterations between two readings of the host clock for the pose's time budget ([`super::mate::Assembly::pose_ms`]).
const LOOP_CLOCK_STRIDE: usize = 8;

/// The component at the far end (target side) of mate `mi`; `usize::MAX` for the world (a connector on no component).
fn far_end(br: &Brep, mi: usize) -> Option<usize> {
    let m = &br.asm.mates[mi];
    match m.ext.as_deref() {
        Some(e) => Some(e.tc),
        None => br.component_of(&m.target),
    }
}

/// Components on a closed loop and the mates that tie them (to each other or to ground).
struct Loops {
    /// Free components on a loop, in component order.
    vars: Vec<usize>,
    /// Mates with one end on a loop component and the other on a loop component or on ground.
    mates: Vec<usize>,
}

/// The part a frozen component rides on: a component held by exactly one drive of its own (a driven or held hinge, slot or slide)
/// (or a connector revolute or slider) is placed by that drive relative to the drive's target ([`super::mate_kinds::apply_posts`]), so it moves rigidly with that
/// target. `None`: not frozen, fixed, or held some other way (two drives, a connector drive).
fn rides_on(br: &Brep, k: usize, ends: &[Option<usize>]) -> Option<usize> {
    let asm = &br.asm;
    if !asm.frozen.contains(&k) || asm.components[k].fixed {
        return None;
    }
    let mut on = None;
    for (mi, m) in asm.mates.iter().enumerate() {
        if m.mover != k || !matches!(m.kind, K::Hinge | K::Slot | K::Slide | K::Revolute | K::Slider) {
            continue;
        }
        let Some(e) = m.ext.as_deref() else { continue };
        // (a connector joint is measured from its connectors, so it has no creation pose)
        if e.drive.is_none() || (e.creation.is_none() && !m.kind.is_connector_joint()) {
            continue;
        }
        if on.is_some() {
            return None;
        }
        on = Some(ends[mi]?);
    }
    on.filter(|&t| t < asm.components.len() && t != k)
}

/// Per component, the node it moves as in the joint solve: itself (a free part), `n` (ground: fixed, or frozen where nothing
/// moves it), or for a frozen part that rides on a free part ([`rides_on`]) the free part at the end of the chain. `None`: the
/// rides form a cycle.
fn carriers(br: &Brep, ends: &[Option<usize>]) -> Option<Vec<usize>> {
    let asm = &br.asm;
    let n = asm.components.len();
    let rides: Vec<Option<usize>> = (0..n).map(|k| rides_on(br, k, ends)).collect();
    let mut out = vec![n; n];
    for k in 0..n {
        let mut c = k;
        let mut steps = 0;
        while let Some(t) = rides[c] {
            c = t;
            steps += 1;
            if steps > n {
                return None;
            }
        }
        out[k] = if asm.components[c].fixed || asm.frozen.contains(&c) { n } else { c };
    }
    Some(out)
}

fn loops(br: &Brep, ends: &[Option<usize>], carrier: &[usize]) -> Loops {
    let asm = &br.asm;
    let n = asm.components.len();
    let ground = n;
    let node = |k: usize| if k >= n { ground } else { carrier[k] };
    // connections between nodes (several mates between the same two count as one)
    let mut pairs: Vec<(usize, usize)> = vec![];
    for (mi, m) in asm.mates.iter().enumerate() {
        let Some(t) = ends[mi] else { continue };
        let (a, b) = (node(m.mover), node(t));
        if a != b {
            let p = (a.min(b), a.max(b));
            if !pairs.contains(&p) {
                pairs.push(p);
            }
        }
    }
    fn root(up: &mut [usize], mut x: usize) -> usize {
        while up[x] != x {
            up[x] = up[up[x]];
            x = up[x];
        }
        x
    }
    let mut on = vec![false; n + 1];
    for (i, &(a, b)) in pairs.iter().enumerate() {
        let mut up: Vec<usize> = (0..=n).collect();
        for (j, &(c, d)) in pairs.iter().enumerate() {
            if j != i {
                let (rc, rd) = (root(&mut up, c), root(&mut up, d));
                up[rc] = rd;
            }
        }
        if root(&mut up, a) == root(&mut up, b) {
            on[a] = true;
            on[b] = true;
        }
    }
    let vars: Vec<usize> = (0..n).filter(|&k| on[k]).collect();
    let mates = (0..asm.mates.len())
        .filter(|&mi| {
            let Some(t) = ends[mi] else { return false };
            let (a, b) = (node(asm.mates[mi].mover), node(t));
            a != b && (on[a] || a == ground) && (on[b] || b == ground)
        })
        .collect();
    Loops { vars, mates }
}

/// The records of a mate seen with its mover moved by `dm` and its target by `dt` (`keep_n`: the plane normals are world axes).
fn map_rec(r: &Rec, dm: &Xf, dt: &Xf, keep_n: bool) -> Rec {
    let (mp, mv) = (|p: Vec3| dm.point(p), |v: Vec3| dm.vec(v));
    let (tp, tv) = (|p: Vec3| dt.point(p), |v: Vec3| dt.vec(v));
    match *r {
        Rec::Dir { a, b, s } => Rec::Dir { a: mv(a), b: tv(b), s },
        Rec::PtPlane { p, q, n, d } => Rec::PtPlane { p: mp(p), q: tp(q), n: if keep_n { n } else { tv(n) }, d },
        Rec::PtLine { p, q, u } => Rec::PtLine { p: mp(p), q: tp(q), u: tv(u) },
        Rec::DirDot { a, b, c } => Rec::DirDot { a: mv(a), b: tv(b), c },
        Rec::PtDist { p, q, d } => Rec::PtDist { p: mp(p), q: tp(q), d },
        Rec::LineDist { p, q, u, d } => Rec::LineDist { p: mp(p), q: tp(q), u: tv(u), d },
        Rec::PlanePt { p, n, q, d } => Rec::PlanePt { p: mp(p), n: mv(n), q: tp(q), d },
    }
}

fn is_ang(r: &Rec) -> bool {
    matches!(r, Rec::Dir { .. } | Rec::DirDot { .. })
}

/// One mate in the joint solve: its records at the start, which unknowns move its two sides.
struct Term {
    mate: usize,
    recs: Vec<Rec>,
    keep_n: bool,
    mv: Option<usize>,
    tv: Option<usize>,
}

impl Term {
    /// Residual rows (mm; angular rows times `l`) with the unknowns at `d`.
    fn eval(&self, d: &[Xf], l: f64, out: &mut Vec<f64>) {
        let id = Xf::IDENTITY;
        let dm = self.mv.map_or(&id, |v| &d[v]);
        let dt = self.tv.map_or(&id, |v| &d[v]);
        let mut rs: Vec<Row> = Vec::with_capacity(4);
        for r in &self.recs {
            rs.clear();
            rows(&map_rec(r, dm, dt, self.keep_n), &id.r, Vec3::ZERO, Vec3::ZERO, &mut rs);
            let k = if is_ang(r) { l } else { 1.0 };
            out.extend(rs.iter().map(|x| x.r * k));
        }
    }
}

/// Rotation by the vector `w` (radians) about `c`, then the translation `t`.
fn step_xf(c: Vec3, w: Vec3, t: Vec3) -> Xf {
    let a = w.len();
    let mut x = if a > 0.0 { Xf::rotation(w.scale(1.0 / a), a) } else { Xf::IDENTITY };
    let rc = x.vec(c);
    x.t = [c.x - rc.x + t.x, c.y - rc.y + t.y, c.z - rc.z + t.z];
    x
}

/// Solve `a x = b` for a symmetric positive definite `a` (Cholesky); `None` when it is not.
fn cholesky_solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut l = vec![vec![0.0f64; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(s > 0.0) || !s.is_finite() {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    let mut y = vec![0.0f64; n];
    for i in 0..n {
        let mut s = b[i];
        for k in 0..i {
            s -= l[i][k] * y[k];
        }
        y[i] = s / l[i][i];
    }
    let mut x = vec![0.0f64; n];
    for i in (0..n).rev() {
        let mut s = y[i];
        for k in i + 1..n {
            s -= l[k][i] * x[k];
        }
        x[i] = s / l[i][i];
    }
    Some(x)
}

fn conflict(names: Vec<String>) -> FeatureError {
    let e = FeatureError::new(MATE_CONFLICT);
    if names.is_empty() {
        e
    } else {
        e.with("mates", Json::Arr(names.into_iter().map(Json::Str).collect()))
    }
}

/// Up to three mate ids, the largest misfit first, of the `(misfit, mate)` pairs above `tol`.
fn worst(mut v: Vec<(f64, usize)>, br: &Brep, tol: f64) -> Vec<String> {
    v.retain(|x| x.0 > tol || !x.0.is_finite());
    v.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut out: Vec<String> = vec![];
    for (_, mi) in v {
        let id = &br.asm.mates[mi].id;
        if !out.contains(id) {
            out.push(id.clone());
        }
        if out.len() == 3 {
            break;
        }
    }
    out
}

/// Driven connector revolutes and sliders (`(mate, radians or mm)`) applied without a solve: the parts on one side of the joint
/// are turned or slid about it as one rigid body, whichever way round the joints were written. Every joint inside the side and
/// outside it keeps its value exactly, the free motions of cylindrical and planar ones included, at any size of assembly and for
/// any size of turn.
///
/// The side is what hangs together once the joints between the two driven parts are left out. Where the sides are still tied,
/// planar, then also cylindrical, joints that the motion does not disturb (a washer on a pin) are left out, and then put back one
/// at a time while the sides stay apart, so only those tying the two sides are dropped. The side without a fixed part moves (the
/// `a` side when neither has one). Any other joint to a fixed part grounds a side, a planar one too: a part laid on the frame by a
/// planar joint stays, and the other side of the driven joint turns. A driver already at its value moves nothing.
///
/// `false`: the assembly has mates other than connector joints and limits, or the two sides stay tied or are both grounded; the
/// parts may then have moved (the caller undoes it). `true`: the caller still runs [`verify`].
pub(crate) fn move_sides(br: &mut Brep, driven: &[(usize, f64)]) -> bool {
    let n = br.asm.components.len();
    if br.asm.mates.iter().any(|m| m.kind != K::Limits && !m.kind.is_connector_joint()) {
        return false;
    }
    // fixed parts and the world are one node, past the parts
    let ground = n;
    for &(mi, want) in driven {
        let node = |k: usize| if k >= n || br.asm.components[k].fixed { ground } else { k };
        let ends: Vec<Option<(usize, usize)>> = br.asm.mates.iter().enumerate().map(|(i, m)| Some((node(m.mover), node(far_end(br, i)?)))).collect();
        let m = &br.asm.mates[mi];
        let (Some((a, b)), Some((fm, ft))) = (ends[mi], joint_frames(&br.asm, m)) else { return false };
        // the motion that takes the `a` side to the value: a turn about, or a slide along, the target's z
        let (turn, by) = match m.kind {
            K::Revolute => (true, want - ft.z.dot(ft.x.cross(fm.x)).atan2(ft.x.dot(fm.x))),
            K::Slider => (false, want - ft.z.dot(fm.o - ft.o)),
            _ => return false,
        };
        if if turn { by.sin().atan2(by.cos()).abs() <= ANG_TOL } else { by.abs() <= POS_TOL } {
            continue;
        }
        // whether that motion leaves a planar (cylindrical) joint met with only one of its two parts moved
        let undisturbed = |i: usize, kind: K| {
            let other = &br.asm.mates[i];
            let Some((_, g)) = joint_frames(&br.asm, other).filter(|_| other.kind == kind) else { return false };
            let parallel = ft.z.cross(g.z).len() < ANG_TOL;
            match (kind, turn) {
                (K::Planar, true) => parallel,
                (K::Planar, false) => ft.z.dot(g.z).abs() < ANG_TOL,
                (K::Cylindrical, true) => parallel && (g.o - ft.o).cross(ft.z).len() < POS_TOL,
                (K::Cylindrical, false) => parallel,
                _ => false,
            }
        };
        // the side to move and its sense, with the mates `out` left out: `None` while the two sides are tied or both grounded
        let separate = |out: &[usize]| {
            let ties: Vec<(usize, usize)> = (0..br.asm.mates.len())
                .filter(|&i| br.asm.mates[i].kind != K::Limits && !out.contains(&i))
                .filter_map(|i| ends[i])
                .filter(|&p| p != (a, b) && p != (b, a))
                .collect();
            let reach = |from: usize| {
                let mut seen = vec![false; n + 1];
                seen[from] = true;
                let mut todo = vec![from];
                while let Some(x) = todo.pop() {
                    for &(p, q) in &ties {
                        for (u, v) in [(p, q), (q, p)] {
                            if u == x && !seen[v] {
                                seen[v] = true;
                                todo.push(v);
                            }
                        }
                    }
                }
                seen
            };
            let (near, far) = (reach(a), reach(b));
            match (near[b], near[ground], far[ground]) {
                (false, false, _) => Some((near, 1.0)),
                (false, true, false) => Some((far, -1.0)),
                _ => None,
            }
        };
        let mut found = separate(&[]);
        for kinds in [&[K::Planar][..], &[K::Planar, K::Cylindrical]] {
            if found.is_some() {
                break;
            }
            let mut out: Vec<usize> = (0..br.asm.mates.len()).filter(|&i| kinds.iter().any(|&k| undisturbed(i, k))).collect();
            found = separate(&out);
            if found.is_none() {
                continue;
            }
            // put back what does not tie the sides: joints between free parts first (those parts travel together), and of
            // those the cylindrical ones first
            let mut back = out.clone();
            back.sort_by_key(|&i| (ends[i].is_some_and(|(p, q)| p == ground || q == ground), br.asm.mates[i].kind == K::Planar));
            for i in back {
                let fewer: Vec<usize> = out.iter().copied().filter(|&o| o != i).collect();
                // the side that moves must not change, or the order the mates are listed in would pick the part that turns
                if let Some(f) = separate(&fewer).filter(|f| found.as_ref().is_some_and(|g| g.1 == f.1)) {
                    (out, found) = (fewer, Some(f));
                }
            }
        }
        let Some((side, sign)) = found else { return false };
        let x = if turn { axis_rot(ft.o, ft.z, sign * by) } else { Xf::translation(ft.z.scale(sign * by)) };
        for k in (0..n).filter(|&k| side[k]) {
            place(br, k, &x);
        }
    }
    true
}

/// Move component `k` by `x` (journalled).
fn place(br: &mut Brep, k: usize, x: &Xf) {
    super::mate::journal(br, k);
    let range = br.asm.components[k].range.clone();
    x.range(br.body.as_mut().unwrap(), &range);
    let comp = &mut br.asm.components[k];
    comp.place = x.compose(&comp.place);
}

/// Joint solve of the components on closed loops (motion studies, see the module doc). A frozen part held by one drive of its own
/// on a loop part ([`rides_on`]: a driven or held hinge, slot or slide) is solved as that part (the drive fixes it to it), so a
/// loop driven from a joint inside it closes here too. `Ok(false)`: no loop, or one this solver does not take (a gear, screw or
/// rack-and-pinion coupling, a symmetric mate, a frozen part held some other way on a loop part): the caller's
/// Gauss-Seidel pass does everything as before. `Ok(true)`: the loops are closed (the parts moved there). `Err(mateConflict)`:
/// no placement closes them, with the worst mates in `mates`.
pub(crate) fn solve_loops(br: &mut Brep, order: &[usize]) -> Result<bool, FeatureError> {
    if br.body.is_none() {
        return Ok(false);
    }
    let n = br.asm.components.len();
    let ends: Vec<Option<usize>> = (0..br.asm.mates.len()).map(|mi| far_end(br, mi)).collect();
    let Some(carrier) = carriers(br, &ends) else { return Ok(false) };
    let lp = loops(br, &ends, &carrier);
    if lp.vars.is_empty() {
        return Ok(false);
    }
    let grounded = |k: usize| k >= n || carrier[k] == n;
    for (mi, m) in br.asm.mates.iter().enumerate() {
        let on = lp.mates.contains(&mi);
        if on && matches!(m.kind, K::Gear | K::RackPinion | K::Screw | K::Symmetric) {
            return Ok(false);
        }
        // a frozen part is ground here only when it rides on ground: one driven on a loop part moves with it
        // (one that rides on a loop part through its single drive moves with that part: it is solved as that part)
        if br.asm.frozen.contains(&m.mover) && carrier[m.mover] == n && m.ext.is_some() && ends[mi].is_some_and(|t| !grounded(t)) {
            return Ok(false);
        }
    }
    // the frozen (driven) parts go where their drives put them first, as the Gauss-Seidel pass would
    for &k in order {
        if br.asm.frozen.contains(&k) && !br.asm.components[k].fixed && br.asm.mates.iter().any(|m| m.mover == k && m.ext.is_some()) {
            super::mate_kinds::apply_posts(br, k)?;
        }
    }
    let body = br.body.as_ref().unwrap();
    let slot = |k: usize| if k < n { lp.vars.iter().position(|&v| v == carrier[k]) } else { None };
    let mut terms: Vec<Term> = vec![];
    for &mi in &lp.mates {
        let m = &br.asm.mates[mi];
        if m.kind == K::Limits {
            // (an inequality: the limit post and the final check deal with it)
            continue;
        }
        let recs = if m.ext.is_some() { recs_ext(&br.asm, body, m) } else { mate_recs(body, m) };
        let Ok(recs) = recs else { return Ok(false) };
        if recs.is_empty() {
            continue;
        }
        let t = ends[mi].unwrap();
        terms.push(Term { mate: mi, recs, keep_n: m.kind == K::Lock, mv: slot(m.mover), tv: if t < n { slot(t) } else { None } });
    }
    let nv = lp.vars.len();
    let mut cen = vec![Vec3::ZERO; nv];
    let mut l = 1.0f64;
    for (v, &k) in lp.vars.iter().enumerate() {
        if let Some((lo, hi)) = comp_box(body, &br.asm.components[k].range) {
            cen[v] = (lo + hi).scale(0.5);
            l = l.max(lo.dist(hi) * 0.5);
        }
    }
    // rows of every term, and which terms each unknown touches
    let eval_all = |d: &[Xf]| -> Vec<f64> {
        let mut out = vec![];
        for t in &terms {
            t.eval(d, l, &mut out);
        }
        out
    };
    let mut offs = vec![0usize; terms.len() + 1];
    {
        let id = vec![Xf::IDENTITY; nv];
        for (i, t) in terms.iter().enumerate() {
            let mut o = vec![];
            t.eval(&id, l, &mut o);
            offs[i + 1] = offs[i] + o.len();
        }
    }
    let nr = offs[terms.len()];
    let touch: Vec<Vec<usize>> = (0..nv).map(|v| (0..terms.len()).filter(|&i| terms[i].mv == Some(v) || terms[i].tv == Some(v)).collect()).collect();
    let nc = 6 * nv;
    // converged: every row within this (mm; an angle row is the angle times l)
    let eps = 1e-10 * l;
    let maxabs = |r: &[f64]| r.iter().fold(0.0f64, |a, x| if x.is_finite() { a.max(x.abs()) } else { f64::INFINITY });
    let sq = |r: &[f64]| r.iter().map(|x| x * x).sum::<f64>();
    let mut d = vec![Xf::IDENTITY; nv];
    let mut r = eval_all(&d);
    let mut f = sq(&r);
    let mut mu = 1e-6;
    let mut converged = maxabs(&r) <= eps;
    let h = 1e-5;
    let mut it = 0;
    while !converged && it < MAX_IT {
        // the pose's time budget (read every few iterations: one iteration of a large loop can take a while)
        if it > 0 && it % LOOP_CLOCK_STRIDE == 0 && super::mate::pose_out_of_time(br) {
            let mut v = vec![];
            for (i, t) in terms.iter().enumerate() {
                v.push((maxabs(&r[offs[i]..offs[i + 1]]), t.mate));
            }
            let names = worst(v, br, eps);
            let mut e = super::mate::budget_exceeded(br, None, &format!("after {it} joint loop iterations, out of time ({} ms budget)", br.asm.pose_ms));
            if !names.is_empty() {
                e = e.with("mates", Json::Arr(names.into_iter().map(Json::Str).collect()));
            }
            return Err(e);
        }
        it += 1;
        // Jacobian by central differences of a small twist of each unknown (rotation columns scaled by l)
        let mut jac = vec![vec![0.0f64; nc]; nr];
        for v in 0..nv {
            let c = d[v].point(cen[v]);
            for col in 0..6 {
                let mut e = [0.0f64; 6];
                for (sgn, slot_) in [(1.0, 0usize), (-1.0, 1usize)] {
                    e[col] = sgn * h;
                    let x = step_xf(c, Vec3::new(e[0], e[1], e[2]).scale(1.0 / l), Vec3::new(e[3], e[4], e[5]));
                    let mut dd = d.clone();
                    dd[v] = x.compose(&d[v]);
                    for &ti in &touch[v] {
                        let mut o = vec![];
                        terms[ti].eval(&dd, l, &mut o);
                        for (k, val) in o.iter().enumerate() {
                            let row = offs[ti] + k;
                            if slot_ == 0 {
                                jac[row][6 * v + col] += val;
                            } else {
                                jac[row][6 * v + col] -= val;
                            }
                        }
                    }
                }
            }
        }
        for row in jac.iter_mut() {
            for x in row.iter_mut() {
                *x /= 2.0 * h;
            }
        }
        let mut a = vec![vec![0.0f64; nc]; nc];
        let mut g = vec![0.0f64; nc];
        for (ri, row) in jac.iter().enumerate() {
            for i in 0..nc {
                if row[i] == 0.0 {
                    continue;
                }
                g[i] -= row[i] * r[ri];
                for k in 0..nc {
                    a[i][k] += row[i] * row[k];
                }
            }
        }
        let dmax = (0..nc).fold(0.0f64, |m, i| m.max(a[i][i])).max(1e-300);
        let mut stepped = false;
        while mu <= 1e8 {
            let mut am = a.clone();
            for i in 0..nc {
                am[i][i] += mu * dmax;
            }
            let Some(x) = cholesky_solve(&am, &g) else {
                mu *= 10.0;
                continue;
            };
            let mut nd = d.clone();
            for v in 0..nv {
                let mut w = Vec3::new(x[6 * v], x[6 * v + 1], x[6 * v + 2]).scale(1.0 / l);
                let wl = w.len();
                if wl > 0.5 {
                    w = w.scale(0.5 / wl);
                }
                let c = d[v].point(cen[v]);
                nd[v] = step_xf(c, w, Vec3::new(x[6 * v + 3], x[6 * v + 4], x[6 * v + 5])).compose(&d[v]);
            }
            let nr_ = eval_all(&nd);
            let nf = sq(&nr_);
            if nf < f {
                d = nd;
                r = nr_;
                f = nf;
                mu = (mu * 0.1).max(1e-15);
                stepped = true;
                break;
            }
            mu *= 10.0;
        }
        converged = maxabs(&r) <= eps;
        if !stepped {
            break;
        }
    }
    if !converged {
        let mut v = vec![];
        for (i, t) in terms.iter().enumerate() {
            v.push((maxabs(&r[offs[i]..offs[i + 1]]), t.mate));
        }
        return Err(conflict(worst(v, br, eps)));
    }
    for (v, &k) in lp.vars.iter().enumerate() {
        let x = d[v];
        if x == Xf::IDENTITY {
            continue;
        }
        // the part, then the frozen parts that ride on it (their drives hold them to it, so they move as it does)
        for c in std::iter::once(k).chain((0..n).filter(|&c| c != k && carrier[c] == k)) {
            place(br, c, &x);
        }
    }
    Ok(true)
}

/// The check of a pose before it is returned (see the module doc): `Err(mateConflict)` with the worst mates when a mate is off
/// by more than [`POS_TOL`] / [`ANG_TOL`] or a limit is passed. Couplings (gear, screw, rack and pinion) are placed exactly by
/// their own step and are not measured here.
pub(crate) fn verify(br: &Brep) -> Result<(), FeatureError> {
    let Some(body) = br.body.as_ref() else { return Ok(()) };
    let mut bad: Vec<(f64, usize)> = vec![];
    for (mi, m) in br.asm.mates.iter().enumerate() {
        if matches!(m.kind, K::Gear | K::RackPinion | K::Limits) {
            continue;
        }
        let recs = if m.ext.is_some() { recs_ext(&br.asm, body, m) } else { mate_recs(body, m) };
        let Ok(recs) = recs else {
            bad.push((f64::INFINITY, mi));
            continue;
        };
        let (mut pos, mut ang) = (0.0f64, 0.0f64);
        let mut rs: Vec<Row> = vec![];
        for r in &recs {
            let (a, p) = rows(r, &Xf::IDENTITY.r, Vec3::ZERO, Vec3::ZERO, &mut rs);
            pos = pos.max(p);
            ang = ang.max(a);
        }
        if !(pos <= POS_TOL && ang <= ANG_TOL) {
            bad.push(((pos / POS_TOL).max(ang / ANG_TOL), mi));
        }
    }
    if !bad.is_empty() {
        return Err(conflict(worst(bad, br, 0.0)));
    }
    if !br.asm.skip_limits {
        if let Some(hit) = limit_violation(br) {
            return Err(conflict(vec![hit.mate]));
        }
    }
    Ok(())
}
