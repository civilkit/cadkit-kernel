//! Which control points of a B-spline net are one point: the two boundary lines that meet at the seam of a closed
//! net, and a boundary line that collapses to one point (a pole or an apex).
//!
//! Adapted from solidcore (tangency-labs/solidcraft, commit 23e6bdd8,
//! `solidcore/crates/solidcore/src/nurbs/b_spline_surface/net_ties.rs`, Copyright (c) 2026 The solidcore
//! contributors, Apache-2.0; see `LICENSE-APACHE` and `NOTICE` in this crate). Modified: re-typed onto
//! [`BSplineSurface`] (row-major `ctrl`, `i * nv + j`), the union of tied groups kept in a plain map, errors dropped
//! (a malformed net has no ties), and the seam test also asks for equal weights pair by pair (the closure rule of
//! that crate's `closure.rs::closes_within`: with unequal weights the two boundary curves can differ while the
//! points agree), and the flags [`closed`] and [`poles`] added for the `surfaceNet` query.

use crate::nurbs::bsurf::BSplineSurface;
use std::collections::BTreeMap;

/// A control point by its u and v indices.
pub type Index = (usize, usize);

/// The tied groups as they are joined: each point's group, named by its least member.
#[derive(Default)]
struct Ties(BTreeMap<Index, Index>);

impl Ties {
    fn group(&self, p: Index) -> Index {
        self.0.get(&p).copied().unwrap_or(p)
    }

    /// Join the groups of `a` and `b` under the lesser name.
    fn tie(&mut self, a: Index, b: Index) {
        let (ga, gb) = (self.group(a), self.group(b));
        self.0.entry(a).or_insert(ga);
        self.0.entry(b).or_insert(gb);
        let (keep, gone) = if ga <= gb { (ga, gb) } else { (gb, ga) };
        if keep == gone {
            return;
        }
        for g in self.0.values_mut() {
            if *g == gone {
                *g = keep;
            }
        }
    }

    fn groups(self) -> Vec<Vec<Index>> {
        let mut by_name: BTreeMap<Index, Vec<Index>> = BTreeMap::new();
        for (p, g) in self.0 {
            by_name.entry(g).or_default().push(p);
        }
        by_name.into_values().collect()
    }
}

/// Are the knots of one direction clamped (first and last knot of multiplicity above the degree), so the net's first
/// and last lines in that direction are the surface's boundary curves?
pub fn clamped(knots: &[f64], degree: usize) -> bool {
    let n = knots.len();
    if n < 2 * (degree + 1) {
        return false;
    }
    knots[..=degree].iter().all(|&k| k == knots[0]) && knots[n - degree - 1..].iter().all(|&k| k == knots[n - 1])
}

/// The net's line `i` fixed (running in v) for `dir == 0`, or `j` fixed (running in u) for `dir == 1`.
fn line(s: &BSplineSurface, dir: usize, at: usize) -> Vec<Index> {
    if dir == 0 {
        (0..s.nv).map(|j| (at, j)).collect()
    } else {
        (0..s.nu).map(|i| (i, at)).collect()
    }
}

fn count(s: &BSplineSurface, dir: usize) -> usize {
    if dir == 0 {
        s.nu
    } else {
        s.nv
    }
}

fn clamped_in(s: &BSplineSurface, dir: usize) -> bool {
    if dir == 0 {
        clamped(&s.knots_u, s.deg_u)
    } else {
        clamped(&s.knots_v, s.deg_v)
    }
}

/// Is the net closed in direction `dir` (0 = u, 1 = v): clamped there, more than one line, and its first and last
/// lines one curve (each point within `tol` of its twin, the weights equal pair by pair).
pub fn closed(s: &BSplineSurface, dir: usize, tol: f64) -> bool {
    let n = count(s, dir);
    if !(clamped_in(s, dir) && n > 1 && tol.is_finite() && tol >= 0.0) {
        return false;
    }
    line(s, dir, 0).into_iter().zip(line(s, dir, n - 1)).all(|((ai, aj), (bi, bj))| s.cp(ai, aj).dist(s.cp(bi, bj)) <= tol && s.weight(ai, aj) == s.weight(bi, bj))
}

/// The boundary lines of clamped directions that collapse to one point (every point within `tol` of the first):
/// `"u0"` / `"u1"` for the first / last line in u (the net's rows `i = 0` / `i = nu - 1`), `"v0"` / `"v1"` in v.
pub fn poles(s: &BSplineSurface, tol: f64) -> Vec<&'static str> {
    let mut out = vec![];
    for (dir, names) in [(0usize, ["u0", "u1"]), (1, ["v0", "v1"])] {
        let n = count(s, dir);
        if !(clamped_in(s, dir) && n > 1) {
            continue;
        }
        for (name, at) in names.into_iter().zip([0, n - 1]) {
            let l = line(s, dir, at);
            let (hi, hj) = l[0];
            if l.len() > 1 && l[1..].iter().all(|&(i, j)| s.cp(i, j).dist(s.cp(hi, hj)) <= tol) {
                out.push(name);
            }
        }
    }
    out
}

/// The control points of the net that move together, each group in index order and the groups in the order of their
/// least member; no group for a point that moves alone. A seam ties each point of a closed direction's first line to
/// its twin on the last ([`closed`]); a pole ties all of a collapsed boundary line ([`poles`]). Groups that share a
/// point are one group (a torus's four corners; a pole line holds its seam pair).
pub fn net_ties(s: &BSplineSurface, tol: f64) -> Vec<Vec<Index>> {
    let mut ties = Ties::default();
    for dir in 0..2 {
        if closed(s, dir, tol) {
            let n = count(s, dir);
            for (a, b) in line(s, dir, 0).into_iter().zip(line(s, dir, n - 1)) {
                ties.tie(a, b);
            }
        }
    }
    for name in poles(s, tol) {
        let (dir, at) = match name {
            "u0" => (0, 0),
            "u1" => (0, s.nu - 1),
            "v0" => (1, 0),
            _ => (1, s.nv - 1),
        };
        let l = line(s, dir, at);
        for &p in &l[1..] {
            ties.tie(l[0], p);
        }
    }
    ties.groups()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::convert::surface_to_nurbs;
    use crate::surface::Surface;
    use crate::{Frame, Vec3};
    use std::f64::consts::{FRAC_PI_2, TAU};

    fn frame() -> Frame {
        Frame { o: Vec3::new(1.0, -2.0, 0.5), x: Vec3::X, y: Vec3::Y, z: Vec3::Z }
    }

    #[test]
    fn a_full_cylinder_is_closed_round_and_open_along() {
        let n = surface_to_nurbs(&Surface::Cylinder { frame: frame(), r: 3.0 }, (0.0, TAU), (0.0, 2.0)).unwrap();
        assert!(closed(&n, 0, 1e-9) && !closed(&n, 1, 1e-9));
        assert!(poles(&n, 1e-9).is_empty());
        let t = net_ties(&n, 1e-9);
        assert_eq!(t.len(), n.nv);
        assert!(t.iter().all(|g| g.len() == 2 && g[0].0 == 0 && g[1].0 == n.nu - 1));
        // a quarter is open both ways
        let q = surface_to_nurbs(&Surface::Cylinder { frame: frame(), r: 3.0 }, (0.0, FRAC_PI_2), (0.0, 2.0)).unwrap();
        assert!(!closed(&q, 0, 1e-9) && net_ties(&q, 1e-9).is_empty());
    }

    #[test]
    fn a_sphere_has_two_poles_and_a_seam() {
        let n = surface_to_nurbs(&Surface::Sphere { frame: frame(), r: 2.0 }, (0.0, TAU), (-FRAC_PI_2, FRAC_PI_2)).unwrap();
        assert_eq!(poles(&n, 1e-9), vec!["v0", "v1"]);
        assert!(closed(&n, 0, 1e-9));
        // each pole line is one group, and the seam pairs between them are the others
        let t = net_ties(&n, 1e-9);
        assert_eq!(t.iter().filter(|g| g.len() == n.nu).count(), 2);
        assert_eq!(t.len(), 2 + (n.nv - 2));
    }

    #[test]
    fn a_torus_ties_its_four_corners_and_unclamped_knots_tie_nothing() {
        let n = surface_to_nurbs(&Surface::Torus { frame: frame(), major: 5.0, minor: 1.0 }, (0.0, TAU), (0.0, TAU)).unwrap();
        assert!(closed(&n, 0, 1e-9) && closed(&n, 1, 1e-9));
        let t = net_ties(&n, 1e-9);
        assert!(t.iter().any(|g| g == &vec![(0, 0), (0, n.nv - 1), (n.nu - 1, 0), (n.nu - 1, n.nv - 1)]));
        assert!(!clamped(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0], 3));
        assert!(clamped(&[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], 3));
    }
}
