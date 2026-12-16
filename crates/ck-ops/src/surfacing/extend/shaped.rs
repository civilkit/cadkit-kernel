// Adapted from solidcore (tangency-labs/solidcraft, solidcore/ subtree, commit 23e6bdd), crates/solidcore/src/surface/extend.rs
// (`Local::ruled`, `Local::mirrored_by`, `Local::mirrored`, `mirror`): the three constructions past a clamped end of each row
// of control points (the ruled line with one end weight ratio for all rows, the homogeneous mirror map, the C2 row).
// Copyright (c) 2026 The solidcore contributors. Licensed under the Apache License, Version 2.0.
// Changes: rewritten onto ck-geom's `BSplineSurface` and the rows of `natural.rs`; the face is first cut at its edge (the
// source extends a whole surface); no rounding bounds, distance solve, knot fixup or product form (the source's ruled
// form past the reach of rows with different end weight ratios is not taken: such an ask is refused by the caller as
// not reached); mirror steps planned so that no step leaves a sliver; errors as strings for the caller to map.

//! The other extension shapes of a B-spline surface past one side, from an iso-line `c` of it (the face's edge):
//! the surface is first cut at `c` (the part past it dropped, the end clamped there), then each row of control points
//! across the side is continued past its end in homogeneous coordinates, so rational rows are handled as such.
//!
//! - **Ruled** (`linear`): each row continued by the homogeneous line `H_n + s D`, `D = (p / h) (rho H_n - H_(n-1))`
//!   (`h` the end span's length), with ONE `rho` for every row, the rows' largest end weight ratio `w_(n-1) / w_n` (1
//!   for polynomial rows). A line in homogeneous space projects to a straight line, so the surface is straight across
//!   the side, along each row's end tangent. The homogeneous derivative across is `H_u + mu H` with one `mu` for the
//!   side, so the surface is C1 there (the same first derivatives). Every new weight is `w_n (1 + (i e / h) (rho -
//!   rho_j)) >= w_n`. Rows whose ratio is below the largest have growing weights, and their line ends at a finite
//!   point: the length across saturates (the caller then refuses the distance as not reached).
//! - **Tangent** (`reflective`): the end piece mirrored, `C(b + s) = L C(b - s)`, `L` the linear map of R^4 that fixes
//!   the hyperplane lifted from the plane through the end point normal to the row's last leg and reverses the row's
//!   homogeneous end derivative. For a polynomial row it is the Euclidean mirror in that plane; for a rational row whose
//!   last two weights differ it is a projective map with the same fixed plane. Each row is C1 in homogeneous form
//!   across the side, so the surface is C1. Longer than the row, it mirrors in steps (each mirroring the whole piece
//!   so far).
//! - **Curvature** (`soft`): mirror steps back to the last knot below the end where the row is less than C2 (or the
//!   row's start), with the second new point of each step solved from the C2 condition on the homogeneous rows (closed
//!   form), so the surface is C2 across the side and at every step. An ask that needs more than [`MAX_STEPS`] steps is
//!   refused before any is made (a face whose end span is very short).
//!
//! [`cut_at`] cuts a surface at an iso-line: the caller plans a mirrored shape once and cuts it where the distance is
//! reached, so that the length is one continuous function of the parameter.
//!
//! The caller checks every result (weights, unchanged region, continuity, folds, clearance); nothing here claims more
//! than the construction.

use super::natural::{Hom, Rail, Side};
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;

/// The shape of the extension (the natural one is `natural::extended`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Ruled,
    Tangent,
    Curvature,
}

/// The most mirror steps one extension may take (a size budget, not a convergence limit): Tangent doubles the row a
/// step, Curvature steps by a fixed length (see [`mirror_steps`]), so an ask past it is refused at once.
const MAX_STEPS: usize = 64;

fn lin(a: f64, x: Hom, b: f64, y: Hom) -> Hom {
    [a * x[0] + b * y[0], a * x[1] + b * y[1], a * x[2] + b * y[2], a * x[3] + b * y[3]]
}

fn sub(x: Hom, y: Hom) -> Hom {
    lin(1.0, x, -1.0, y)
}

fn end(r: &Rail) -> f64 {
    r.knots[r.knots.len() - 1]
}

/// The knot `back` places before the end's `p + 1` copies (`u_n` for 0).
fn before_end(r: &Rail, back: usize) -> Result<f64, String> {
    let k = r.knots.len();
    let i = k.checked_sub(r.degree + 2 + back).ok_or("the row is too short")?;
    Ok(r.knots[i])
}

/// The row cut at `c` (inside its domain or at its end): the part past `c` dropped, the end clamped at `c`.
fn cut_back(r: &Rail, c: f64) -> Result<Rail, String> {
    let p = r.degree;
    let (a, b) = r.domain();
    if !(c > a && c <= b) {
        return Err(format!("the edge parameter {c} is not inside the surface's range ({a}, {b}]"));
    }
    let mut x = r.clone();
    x.insert_to(c, p);
    let k = x.knots.iter().position(|&t| t == c).ok_or("the cut knot is missing")?;
    if k < p + 1 {
        return Err("the cut leaves too few control points".into());
    }
    let mut knots = x.knots[..k].to_vec();
    knots.extend(std::iter::repeat(c).take(p + 1));
    Ok(Rail { degree: p, knots, pw: x.pw[..k].to_vec() })
}

/// The row with its end knot down to multiplicity `p`, then the points `ext` and the knots `after` past the joint.
fn joined(r: &Rail, ext: Vec<Hom>, after: &[f64]) -> Rail {
    let mut knots = r.knots[..r.knots.len() - 1].to_vec();
    knots.extend_from_slice(after);
    let mut pw = r.pw.clone();
    pw.extend(ext);
    Rail { degree: r.degree, knots, pw }
}

/// Ruled: the row continued by the homogeneous line `H_n + s D` over `[b, b + e]`, written as one degree-`p` span.
fn ruled(r: &Rail, rho: f64, e: f64) -> Result<Rail, String> {
    let p = r.degree;
    let b = end(r);
    let h = b - before_end(r, 0)?;
    let n = r.pw.len() - 1;
    let (pn, pn1) = (r.pw[n], r.pw[n - 1]);
    let leg = lin(rho, pn, -1.0, pn1);
    let ext = (1..=p).map(|i| lin(1.0, pn, e * i as f64 / h, leg)).collect();
    Ok(joined(r, ext, &vec![b + e; p + 1]))
}

/// The mirror map at a row's end `pn` with the point `pn1` before it: `x - 2 D (n . x) / (n . D)` with `D = pn - pn1`,
/// `n = (w_n nu, -H_n . nu)`, `nu = w_(n-1) H_n - w_n H_(n-1)` (so `n . D = nu . nu`). The hyperplane `n . x = 0` holds
/// `pn` and lifts the plane through its point normal to the last leg. A leg of no length (a pole row) leaves no tangent:
/// the point reflection `2 pn - x` there.
fn mirror(pn: Hom, pn1: Hom) -> impl Fn(Hom) -> Hom {
    let (wn, w1) = (pn[3], pn1[3]);
    let nu = [w1 * pn[0] - wn * pn1[0], w1 * pn[1] - wn * pn1[1], w1 * pn[2] - wn * pn1[2]];
    let nd = nu[0] * nu[0] + nu[1] * nu[1] + nu[2] * nu[2];
    let scale = (pn[0].abs() + pn[1].abs() + pn[2].abs()) * w1.abs() + (pn1[0].abs() + pn1[1].abs() + pn1[2].abs()) * wn.abs();
    let reflect = nd.sqrt() > 1e-14 * scale && nd > 0.0;
    let n: Hom = [wn * nu[0], wn * nu[1], wn * nu[2], -(pn[0] * nu[0] + pn[1] * nu[1] + pn[2] * nu[2])];
    let d = sub(pn, pn1);
    move |x: Hom| {
        if reflect {
            let k = (n[0] * x[0] + n[1] * x[1] + n[2] * x[2] + n[3] * x[3]) / nd;
            lin(1.0, x, -2.0 * k, d)
        } else {
            lin(2.0, pn, -1.0, x)
        }
    }
}

/// One mirror step reflecting the end `b` at `refl` (`domain start <= refl < b`): the piece over `[refl, b]` mapped
/// by the row's mirror and reversed; for Curvature its second new point then from the C2 condition. The new end is
/// `2 b - refl`.
fn mirrored(r: &Rail, refl: f64, curvature: bool) -> Result<Rail, String> {
    let p = r.degree;
    let b = end(r);
    let mut src = r.clone();
    src.insert_to(refl, p);
    let inner: Vec<f64> = src.knots.iter().copied().filter(|&x| x > refl && x < b).collect();
    let len = inner.len() + p + 1;
    if src.pw.len() < len {
        return Err("the mirrored piece is longer than the row".into());
    }
    let piece: Vec<Hom> = src.pw.iter().rev().take(len).copied().collect();
    let n = r.pw.len() - 1;
    let (pn, pn1) = (r.pw[n], r.pw[n - 1]);
    let map = mirror(pn, pn1);
    // the first point after the joint lies on the last leg's line: its image is exactly `2 pn - x`
    let mut q: Vec<Hom> = piece.iter().skip(1).enumerate().map(|(i, &x)| if i == 0 { lin(2.0, pn, -1.0, x) } else { map(x) }).collect();
    let mut knots: Vec<f64> = inner.iter().rev().map(|&x| 2.0 * b - x).collect();
    knots.extend(std::iter::repeat(2.0 * b - refl).take(p + 1));
    if curvature && p >= 2 {
        // the C2 condition across the joint on the homogeneous rows:
        // Q2 = Q1 + g2 [(g1 / h1) ((Pn - Pn1) / h1 - (Pn1 - Pn2) / h2) + (Q1 - Pn) / g1]
        let h1 = b - before_end(r, 0)?;
        let h2 = b - before_end(r, 1)?;
        let (g1, g2) = (knots[0] - b, knots[1] - b);
        let pn2 = r.pw[n - 2];
        let second = lin(1.0 / h1, sub(pn, pn1), -1.0 / h2, sub(pn1, pn2));
        let step = lin(g1 / h1, second, 1.0 / g1, sub(q[0], pn));
        q[1] = lin(1.0, q[0], g2, step);
    }
    Ok(joined(r, q, &knots))
}

/// The piece a Curvature step may mirror: back to the last knot below the end where the row is less than C2 (a knot of
/// multiplicity `p - 1` or more), or the domain start. Mirroring a C2 knot keeps the strip C2 there; mirroring a lower
/// one would carry a kink (or a parameter-only joint) into it. The joint itself has multiplicity `p`, so after the
/// first step every step is at most the one before.
fn curvature_reach(r: &Rail) -> f64 {
    let p = r.degree;
    let b = end(r);
    let a = r.domain().0;
    let low = r
        .knots
        .iter()
        .copied()
        .filter(|&k| k > a && k < b && r.knots.iter().filter(|&&x| x == k).count() + 1 >= p.max(2))
        .fold(a, f64::max);
    b - low
}

/// Tangent or Curvature past the end by `e`: mirror steps, each at most the whole row (Tangent) or back to its last
/// knot below C2 (Curvature, [`curvature_reach`]), planned so that no step is a sliver. Curvature's steps are then of
/// one length, so an ask of more than [`MAX_STEPS`] of them is refused before any is made, as is an ask of more than
/// one step when the step is under a thousandth of the row.
fn mirror_steps(r: &Rail, e: f64, curvature: bool) -> Result<Rail, String> {
    // more than one step by a piece under a thousandth of the row: each step amplifies the row's end (the C2 point
    // grows with the inverse square of the step), so the strip runs away or creases within a few steps
    let tiny = curvature && e > curvature_reach(r) && curvature_reach(r) < 1e-3 * (end(r) - r.domain().0);
    if tiny || (curvature && e > MAX_STEPS as f64 * curvature_reach(r)) {
        let why = if tiny { "under a thousandth of the face, and each step amplifies the face's end".to_string() } else { format!("and would need more than {MAX_STEPS} steps for this distance") };
        return Err(format!("the soft shape steps by the face's end span ({:.3e} in parameter) {why}; the end span is too short", curvature_reach(r)));
    }
    let mut cur = r.clone();
    let mut left = e;
    let mut steps = 0;
    while left > 1e-12 * e {
        steps += 1;
        if steps > MAX_STEPS {
            return Err(format!("the extension needs more than {MAX_STEPS} mirror steps"));
        }
        let b = end(&cur);
        let a = cur.domain().0;
        let most = if curvature { curvature_reach(&cur) } else { b - a };
        let mut step = left.min(most);
        // a remainder of less than a quarter step would be a sliver span: split what is left in two instead
        if left > step && left - step < 0.25 * step {
            step = 0.5 * left;
        }
        let mut refl = b - step;
        // a reflection beside a knot (not on it) is put on it, so no span of rounding size is made
        if let Some(&k) = cur.knots.iter().find(|&&k| k != refl && k >= a && k < b && (k - refl).abs() <= 1e-12 * (b - a)) {
            refl = k;
            step = b - k;
        }
        cur = mirrored(&cur, refl, curvature)?;
        left -= step;
    }
    Ok(cur)
}

/// `s` cut at the iso-line `c` on `side` and carried past it by the parameter `e > 0` with the shape `kind`. The result
/// has the same parameterisation up to `c`. Errors: a weight of the new net that is not positive ("a weight ..."), too
/// many mirror steps, a malformed result.
pub fn shaped(s: &BSplineSurface, side: Side, c: f64, kind: Kind, e: f64) -> Result<BSplineSurface, String> {
    if !(e > 0.0 && e.is_finite()) {
        return Err(format!("the extension parameter {e} is not positive"));
    }
    if !side.across_u() {
        let t = s.transposed();
        let side_t = if side == Side::VLo { Side::ULo } else { Side::UHi };
        return shaped(&t, side_t, c, kind, e).map(|x| x.transposed());
    }
    let rational = s.weights.is_some();
    let cc = s.knots_u[0] + s.knots_u[s.knots_u.len() - 1];
    let rows: Vec<Rail> = (0..s.nv)
        .map(|j| {
            let pw = (0..s.nu)
                .map(|i| {
                    let (p, w) = (s.cp(i, j), s.weight(i, j));
                    [p.x * w, p.y * w, p.z * w, w]
                })
                .collect();
            let r = Rail { degree: s.deg_u, knots: s.knots_u.clone(), pw };
            if side.low() {
                cut_back(&r.reflected(cc), cc - c)
            } else {
                cut_back(&r, c)
            }
        })
        .collect::<Result<_, _>>()?;
    let rho = if rational {
        rows.iter().map(|r| r.pw[r.pw.len() - 2][3] / r.pw[r.pw.len() - 1][3]).fold(f64::NEG_INFINITY, f64::max)
    } else {
        1.0
    };
    let rows: Vec<Rail> = rows
        .iter()
        .map(|r| {
            let x = match kind {
                Kind::Ruled => ruled(r, rho, e)?,
                Kind::Tangent => mirror_steps(r, e, false)?,
                Kind::Curvature => mirror_steps(r, e, true)?,
            };
            Ok(if side.low() { x.reflected(cc) } else { x })
        })
        .collect::<Result<_, String>>()?;
    assemble(s, &rows)
}

/// `s` cut at the iso-line `x` across `side`: the part on the far side of `x` (past it in the direction of `side`)
/// dropped, the new end clamped at `x`. A cut within rounding of a knot is put on the knot, so no sliver span is made.
pub fn cut_at(s: &BSplineSurface, side: Side, x: f64) -> Result<BSplineSurface, String> {
    if !side.across_u() {
        let t = s.transposed();
        let side_t = if side == Side::VLo { Side::ULo } else { Side::UHi };
        return cut_at(&t, side_t, x).map(|y| y.transposed());
    }
    let (lo, hi) = (s.knots_u[0], s.knots_u[s.knots_u.len() - 1]);
    let x = s.knots_u.iter().copied().find(|&k| (k - x).abs() <= 1e-12 * (hi - lo)).unwrap_or(x);
    let cc = lo + hi;
    let rows: Vec<Rail> = (0..s.nv)
        .map(|j| {
            let pw = (0..s.nu)
                .map(|i| {
                    let (p, w) = (s.cp(i, j), s.weight(i, j));
                    [p.x * w, p.y * w, p.z * w, w]
                })
                .collect();
            let r = Rail { degree: s.deg_u, knots: s.knots_u.clone(), pw };
            if side.low() {
                cut_back(&r.reflected(cc), cc - x).map(|y| y.reflected(cc))
            } else {
                cut_back(&r, x)
            }
        })
        .collect::<Result<_, _>>()?;
    assemble(s, &rows)
}

/// The rows (one per column of `s`'s net) as a surface with `s`'s other direction.
fn assemble(s: &BSplineSurface, rows: &[Rail]) -> Result<BSplineSurface, String> {
    let rational = s.weights.is_some();
    let knots = rows[0].knots.clone();
    let nu = rows[0].pw.len();
    if rows.iter().any(|r| r.knots != knots || r.pw.len() != nu) {
        return Err("the rows of the extended net disagree".into());
    }
    let mut ctrl = vec![Vec3::ZERO; nu * s.nv];
    let mut ws = vec![1.0; nu * s.nv];
    for (j, r) in rows.iter().enumerate() {
        for (i, h) in r.pw.iter().enumerate() {
            let w = h[3];
            if !(w > 0.0 && w.is_finite()) {
                return Err(format!("a weight of the extended net is {w:.3e}, not positive"));
            }
            ctrl[i * s.nv + j] = Vec3::new(h[0] / w, h[1] / w, h[2] / w);
            ws[i * s.nv + j] = w;
        }
    }
    BSplineSurface::new(s.deg_u, s.deg_v, knots, s.knots_v.clone(), nu, s.nv, ctrl, if rational { Some(ws) } else { None })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn binom(n: usize, k: usize) -> f64 {
        (0..k).fold(1.0, |a, i| a * (n - i) as f64 / (i + 1) as f64)
    }

    /// The cubic polynomial graph `(u, v, f(u, v))` on [0, 1]^2 as one bicubic Bezier net, with knots inserted.
    fn poly_patch() -> BSplineSurface {
        const A: [[f64; 4]; 4] = [[0.5, -1.0, 0.25, 0.1], [2.0, 0.3, -0.7, 0.0], [-1.5, 0.4, 0.0, 0.2], [0.8, 0.0, -0.3, 0.05]];
        let mut ctrl = vec![];
        for i in 0..4 {
            for j in 0..4 {
                let mut z = 0.0;
                for k in 0..4 {
                    for l in 0..4 {
                        z += A[k][l] * binom(i, k) / binom(3, k) * binom(j, l) / binom(3, l);
                    }
                }
                ctrl.push(Vec3::new(i as f64 / 3.0, j as f64 / 3.0, z));
            }
        }
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        BSplineSurface::new(3, 3, k.clone(), k, 4, 4, ctrl, None).unwrap().insert_knot_u(0.6, 1).insert_knot_v(0.35, 2)
    }

    /// The point and derivatives across `side` at the iso-line `c`, from the side the extension lies on (`out`) or
    /// the face's side, with `d/dtau` pointing outwards.
    fn jet(s: &BSplineSurface, side: Side, c: f64, a: f64, out: bool) -> [Vec3; 3] {
        let t = if side.across_u() { s.clone() } else { s.transposed() };
        let sg = if side.low() { -1.0 } else { 1.0 };
        // the right-hand side is the outer side of a high side
        let right = out != side.low();
        if right {
            let d = t.derivs(c, a, 2);
            [d[0][0], d[1][0] * sg, d[2][0]]
        } else {
            let cc = t.knots_u[0] + t.knots_u[t.knots_u.len() - 1];
            let mut ctrl = vec![];
            let mut ws = vec![];
            for i in (0..t.nu).rev() {
                for j in 0..t.nv {
                    ctrl.push(t.cp(i, j));
                    ws.push(t.weight(i, j));
                }
            }
            let rf = BSplineSurface { knots_u: t.knots_u.iter().rev().map(|&k| cc - k).collect(), ctrl, weights: t.weights.as_ref().map(|_| ws), ..t.clone() };
            let d = rf.derivs(cc - c, a, 2);
            [d[0][0], d[1][0] * -sg, d[2][0]]
        }
    }

    const SIDES: [(Side, f64); 4] = [(Side::ULo, 0.0), (Side::UHi, 1.0), (Side::VLo, 0.0), (Side::VHi, 1.0)];

    /// (u, v) of cross `x`, along `a`.
    fn uv(side: Side, x: f64, a: f64) -> (f64, f64) {
        if side.across_u() {
            (x, a)
        } else {
            (a, x)
        }
    }

    #[test]
    fn ruled_is_the_end_tangent_line_and_keeps_the_face() {
        let s = poly_patch();
        for (side, c) in SIDES.iter().copied().chain([(Side::UHi, 0.8), (Side::VLo, 0.2)]) {
            let e = 0.7;
            let x = shaped(&s, side, c, Kind::Ruled, e).unwrap();
            let sg = if side.low() { -1.0 } else { 1.0 };
            for i in 0..=10 {
                let a = i as f64 / 10.0;
                // the old part up to c is unchanged
                for k in 0..=10 {
                    let y = if side.low() { c + (1.0 - c) * k as f64 / 10.0 } else { c * k as f64 / 10.0 };
                    let (u, v) = uv(side, y, a);
                    assert!(x.eval(u, v).dist(s.eval(u, v)) < 1e-12, "{side:?} {c} old part");
                }
                // past c: P + s T, T the face's derivative across at c
                let [p, t, _] = jet(&s, side, c, a, false);
                for k in 1..=10 {
                    let sp = e * k as f64 / 10.0;
                    let (u, v) = uv(side, c + sg * sp, a);
                    let want = p + t * sp;
                    assert!(x.eval(u, v).dist(want) < 1e-11, "{side:?} {c} s={sp}: {:?} vs {want:?}", x.eval(u, v));
                }
            }
        }
    }

    #[test]
    fn tangent_is_the_mirror_of_the_end_piece_and_c1() {
        // the v = 0 iso-line of a patch whose v degree is 1 is its first row alone: its extension is the Euclidean
        // mirror of the row through the plane at its end normal to its last leg
        let mut ctrl = vec![];
        let row = [Vec3::new(0., 0., 0.), Vec3::new(1., 0., 0.8), Vec3::new(2., 0., 0.3), Vec3::new(3., 0., 1.1), Vec3::new(4., 0.2, 0.4)];
        for p in row {
            ctrl.push(p);
            ctrl.push(p + Vec3::new(0.3, 5.0, 0.1));
        }
        let s = BSplineSurface::new(3, 1, vec![0., 0., 0., 0., 0.5, 1., 1., 1., 1.], vec![0., 0., 1., 1.], 5, 2, ctrl, None).unwrap();
        let (pn, pn1) = (row[4], row[3]);
        let nrm = (pn - pn1).normalize();
        let m = |q: Vec3| q - nrm * (2.0 * (q - pn).dot(nrm));
        // within the row (one step), and past it (a second step mirrors the doubled piece at its new end)
        for e in [0.3, 0.75, 1.0] {
            let x = shaped(&s, Side::UHi, 1.0, Kind::Tangent, e).unwrap();
            for k in 0..=20 {
                let sp = e * k as f64 / 20.0;
                let got = x.eval(1.0 + sp, 0.0);
                let want = m(s.eval(1.0 - sp, 0.0));
                assert!(got.dist(want) < 1e-12, "e={e} s={sp}");
            }
        }
        let x = shaped(&s, Side::UHi, 1.0, Kind::Tangent, 1.6).unwrap();
        // the second step: reflected at u = 2 (the first step's end), the first step's image mirrored again
        let p2 = x.eval(2.0, 0.0);
        let leg = x.derivs(2.0, 0.0, 1)[1][0].normalize();
        let m2 = |q: Vec3| q - leg * (2.0 * (q - p2).dot(leg));
        for k in 1..=10 {
            let sp = 0.6 * k as f64 / 10.0;
            assert!(x.eval(2.0 + sp, 0.0).dist(m2(x.eval(2.0 - sp, 0.0))) < 1e-9, "second step s={sp}");
        }
        // C1 (not C2) across the joint, on every side of the polynomial patch
        let s = poly_patch();
        for (side, c) in SIDES {
            let x = shaped(&s, side, c, Kind::Tangent, 0.4).unwrap();
            for i in 0..=8 {
                let a = i as f64 / 8.0;
                let (o, n) = (jet(&s, side, c, a, false), jet(&x, side, c, a, true));
                assert!(o[0].dist(n[0]) < 1e-12 && o[1].dist(n[1]) < 1e-10 * o[1].len().max(1.0), "{side:?} C1 at {a}");
            }
        }
    }

    #[test]
    fn curvature_is_c2_at_the_joint_and_at_every_step() {
        let s = poly_patch();
        for (side, c) in SIDES.iter().copied().chain([(Side::UHi, 0.8)]) {
            for e in [0.1, 0.4, 1.3] {
                let x = shaped(&s, side, c, Kind::Curvature, e).unwrap();
                let t = if side.across_u() { &x.knots_u } else { &x.knots_v };
                let sg = if side.low() { -1.0 } else { 1.0 };
                // the joint and each step's joint inside the extension
                let mut joints: Vec<f64> = t.iter().copied().filter(|&k| (k - c) * sg >= 0.0 && (k - c) * sg < e * (1.0 - 1e-9)).collect();
                joints.dedup();
                assert!(joints.contains(&c));
                for &k in &joints {
                    for i in 0..=8 {
                        let a = i as f64 / 8.0;
                        let base = if k == c { &s } else { &x };
                        let (o, n) = (jet(base, side, k, a, false), jet(&x, side, k, a, true));
                        let m = o[2].len().max(1.0);
                        assert!(o[0].dist(n[0]) < 1e-11 && o[1].dist(n[1]) < 1e-9 * m && o[2].dist(n[2]) < 1e-7 * m, "{side:?} c={c} e={e} at {k}, {a}: {o:?} {n:?}");
                    }
                }
            }
        }
        // degree 2 across: C2 leaves nothing free, the extension is the natural continuation
        let mut ctrl = vec![];
        for (i, z) in [0.0, 0.7, -0.2, 0.4].iter().enumerate() {
            for y in [0.0, 3.0] {
                ctrl.push(Vec3::new(i as f64, y, *z));
            }
        }
        let s = BSplineSurface::new(2, 1, vec![0., 0., 0., 0.4, 1., 1., 1.], vec![0., 0., 1., 1.], 4, 2, ctrl, None).unwrap();
        let x = shaped(&s, Side::UHi, 1.0, Kind::Curvature, 0.35).unwrap();
        let nat = super::super::natural::extended(&s, Side::UHi, 0.35).unwrap();
        for k in 0..=10 {
            let u = 1.0 + 0.35 * k as f64 / 10.0;
            assert!(x.eval(u, 0.4).dist(nat.eval(u, 0.4)) < 1e-12, "u={u}");
        }
    }

    #[test]
    fn rational_rows_stay_positive_and_c1() {
        // a rational cylinder (quarter circles across, straight along): equal end weight ratios on every row, so the
        // ruled extension is the tangent plane strip itself
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let pts = [Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 4.0, 0.0), Vec3::new(0.0, 4.0, 0.0)];
        let mut ctrl = vec![];
        let mut ws = vec![];
        for (i, p) in pts.iter().enumerate() {
            for z in [0.0, 10.0] {
                ctrl.push(Vec3::new(p.x, p.y, z));
                ws.push(if i == 1 { w } else { 1.0 });
            }
        }
        let s = BSplineSurface::new(2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.], 3, 2, ctrl, Some(ws)).unwrap();
        let x = shaped(&s, Side::UHi, 1.0, Kind::Ruled, 0.8).unwrap();
        let [p, t, _] = jet(&s, Side::UHi, 1.0, 0.3, false);
        for k in 1..=8 {
            let sp = 0.1 * k as f64;
            assert!(x.eval(1.0 + sp, 0.3).dist(p + t * sp) < 1e-12);
        }
        for kind in [Kind::Tangent, Kind::Curvature] {
            for side in [Side::ULo, Side::UHi] {
                let c = if side.low() { 0.0 } else { 1.0 };
                let x = shaped(&s, side, c, kind, 0.5).unwrap();
                assert!(x.weights.as_ref().unwrap().iter().all(|&w| w > 0.0));
                let (o, n) = (jet(&s, side, c, 0.3, false), jet(&x, side, c, 0.3, true));
                assert!(o[0].dist(n[0]) < 1e-12 && o[1].dist(n[1]) < 1e-10 * o[1].len(), "{kind:?} {side:?}");
                if kind == Kind::Curvature {
                    assert!(o[2].dist(n[2]) < 1e-9 * o[2].len(), "{side:?} C2");
                }
            }
        }
    }

    #[test]
    fn a_vanishing_weight_and_a_bad_cut_are_errors() {
        // a conic with middle weight 20: its mirror map sends the far control point to the weight -0.9
        let mut ctrl = vec![];
        let mut ws = vec![];
        for (i, x) in [0.0, 1.0, 2.0].iter().enumerate() {
            for y in [0.0, 1.0] {
                ctrl.push(Vec3::new(*x, y, if i == 1 { 1.0 } else { 0.0 }));
                ws.push(if i == 1 { 20.0 } else { 1.0 });
            }
        }
        let s = BSplineSurface::new(2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.], 3, 2, ctrl, Some(ws)).unwrap();
        let err = shaped(&s, Side::UHi, 1.0, Kind::Tangent, 1.0).unwrap_err();
        assert!(err.contains("weight"), "{err}");
        assert!(shaped(&s, Side::UHi, 1.5, Kind::Ruled, 0.2).is_err());
        assert!(shaped(&s, Side::UHi, 1.0, Kind::Ruled, 0.0).is_err());
    }
}
