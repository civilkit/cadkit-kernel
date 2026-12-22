//! Exact algebraic representation of Cylinder × Quadric (cylinder–sphere, cylinder–cylinder)
//! intersection curves parametrized by angle `θ` around the cylinder axis, using 106-bit `Dd`
//! arithmetic and Sturm–Tarski root isolation (`ck_geom::alg`) via half-angle tangent `t = tan(θ/2)`.
//!
//! Along each cylinder ruling `p(θ, z) = o + r(cos θ x + sin θ y) + z k`, a sphere or second
//! cylinder cuts the ruling in a quadratic `A z^2 + B(θ) z + C(θ) = 0`, so
//! `z(θ) = m(θ) ± sqrt(D(θ))`. Substituting `cos θ = (1 - t^2)/(1 + t^2)` and `sin θ = 2t/(1 + t^2)`
//! turns both branch-turn/node detection (`D(θ) = 0`) and triple-surface plane crossings into exact
//! univariate polynomials solved by Sturm–Tarski isolation — cleanly separating a true node from a
//! near-node bridge (e.g. `r_A = 2` vs `r_B = 1.999999`).

use super::ss::SsCurve;
use ck_geom::alg::{isolate_roots, Poly};
use ck_geom::curve::Curve;
use ck_geom::exact_pred::{Dd, Dd3};
use ck_geom::fit::{interpolate, Param};
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};

/// Trigonometric polynomial `a0 + a1 cos θ + a2 sin θ + a3 cos^2 θ + a4 cos θ sin θ + a5 sin^2 θ`.
#[derive(Debug, Clone, Copy)]
pub struct TrigPoly {
    pub c0: Dd,
    pub cc: Dd,
    pub cs: Dd,
    pub ccc: Dd,
    pub ccs: Dd,
    pub css: Dd,
}

impl TrigPoly {
    pub fn eval(&self, theta: f64) -> Dd {
        let (s, c) = theta.sin_cos();
        let c = Dd::from_f64(c);
        let s = Dd::from_f64(s);
        self.c0 + self.cc * c + self.cs * s + self.ccc * c.sqr() + self.ccs * c * s + self.css * s.sqr()
    }

    /// Numerator polynomial `P(t)` after multiplying `self(θ)` by `(1 + t^2)^2`,
    /// where `cos θ = (1 - t^2)/(1 + t^2)` and `sin θ = 2t/(1 + t^2)` (`t = tan(θ/2)`).
    pub fn half_angle_poly(&self) -> Poly {
        let one = Poly::from_coeffs(vec![Dd::ONE]);
        let t2p1 = Poly::from_coeffs(vec![Dd::ONE, Dd::ZERO, Dd::ONE]); // 1 + t^2
        let t2m1 = Poly::from_coeffs(vec![Dd::ONE, Dd::ZERO, -Dd::ONE]); // 1 - t^2
        let twot = Poly::from_coeffs(vec![Dd::ZERO, Dd::from_f64(2.0)]); // 2t

        let p0 = t2p1.mul(&t2p1).scale(self.c0);
        let pc = t2m1.mul(&t2p1).scale(self.cc);
        let ps = twot.mul(&t2p1).scale(self.cs);
        let pcc = t2m1.mul(&t2m1).scale(self.ccc);
        let pcs = t2m1.mul(&twot).scale(self.ccs);
        let pss = twot.mul(&twot).scale(self.css);
        let _ = one;
        p0.add(&pc).add(&ps).add(&pcc).add(&pcs).add(&pss)
    }

    /// Exact angles `θ ∈ (-π, π]` where `self(θ) = 0`, found via Sturm–Tarski isolation in `t = tan(θ/2)`.
    pub fn roots_theta(&self) -> Vec<f64> {
        let mut out: Vec<f64> = isolate_roots(&self.half_angle_poly(), None)
            .into_iter()
            .map(|r| 2.0 * r.to_f64().atan())
            .collect();
        // Check θ = π (t = ∞), where cos θ = -1, sin θ = 0.
        let at_pi = self.c0 - self.cc + self.ccc;
        let sc = [self.c0, self.cc, self.cs, self.ccc, self.ccs, self.css]
            .iter()
            .map(|x| x.abs().to_f64())
            .fold(1.0_f64, f64::max);
        if at_pi.sign_eps(1e-22 * sc) == 0 {
            out.push(std::f64::consts::PI);
        }
        out.sort_by(|a, b| a.total_cmp(b));
        out
    }
}

/// Exact algebraic intersection curve `p(θ, ±) = o + r(cos θ x + sin θ y) + (mean(θ) ± sqrt(disc(θ))) k`
/// on a circular cylinder.
#[derive(Debug, Clone)]
pub struct AlongCurve {
    pub frame: Frame,
    pub r: f64,
    pub mean: TrigPoly,
    pub disc: TrigPoly,
}

impl AlongCurve {
    /// Construct the exact `AlongCurve` for a circular cylinder intersecting a sphere or a non-parallel cylinder.
    pub fn from_surfaces(cyl: &Surface, other: &Surface) -> Option<AlongCurve> {
        let Surface::Cylinder { frame: f1, r: r1 } = cyl else { return None };
        let o1 = Dd3::from_vec3(f1.o);
        let x1 = Dd3::from_vec3(f1.x).normalize();
        let y1 = Dd3::from_vec3(f1.y).normalize();
        let k1 = Dd3::from_vec3(f1.z).normalize();
        let r1d = Dd::from_f64(*r1);
        let z = Dd::ZERO;

        match other {
            Surface::Sphere { frame: f2, r: r2 } => {
                // |o1 - o2 + r1(c x1 + s y1) + h k1|^2 = r2^2
                // h^2 + 2(d·k1) h + (|d|^2 - r2^2) = 0, where d = w0 + r1(c x1 + s y1)
                let w0 = o1.sub(Dd3::from_vec3(f2.o));
                let r2d = Dd::from_f64(*r2);
                let h_mean = -w0.dot(k1);
                let mean = TrigPoly { c0: h_mean, cc: z, cs: z, ccc: z, ccs: z, css: z };
                // disc(θ) = r2^2 - |w0_perp + r1(c x1 + s y1)|^2
                let w0p = w0.sub(k1.scale(w0.dot(k1)));
                let c0 = r2d.sqr() - w0p.len2() - r1d.sqr();
                let cc = -Dd::from_f64(2.0) * r1d * w0p.dot(x1);
                let cs = -Dd::from_f64(2.0) * r1d * w0p.dot(y1);
                let disc = TrigPoly { c0, cc, cs, ccc: z, ccs: z, css: z };
                Some(AlongCurve { frame: *f1, r: *r1, mean, disc })
            }
            Surface::Cylinder { frame: f2, r: r2 } => {
                // Cylinder 2: |(p - o2)_perp2|^2 = r2^2, where u_perp2 = u - (u·k2) k2.
                // Write p(θ, h) - o2 = w0 + r1(c x1 + s y1) + h k1.
                // Let q(v) = v - (v·k2) k2. Then |q(w0) + r1(c q(x1) + s q(y1)) + h q(k1)|^2 = r2^2.
                let k2 = Dd3::from_vec3(f2.z).normalize();
                let proj = |v: Dd3| v.sub(k2.scale(v.dot(k2)));
                let qk = proj(k1);
                let a = qk.len2();
                if a.to_f64() < 1e-18 {
                    return None; // parallel cylinders
                }
                let inv_a = Dd::ONE / a;
                let w0 = o1.sub(Dd3::from_vec3(f2.o));
                let qw = proj(w0);
                let qx = proj(x1).scale(r1d);
                let qy = proj(y1).scale(r1d);

                // A h^2 + 2 B(θ) h + C(θ) = 0
                // mean(θ) = -B(θ) / A
                let b0 = qw.dot(qk);
                let bc = qx.dot(qk);
                let bs = qy.dot(qk);
                let mean = TrigPoly {
                    c0: -b0 * inv_a,
                    cc: -bc * inv_a,
                    cs: -bs * inv_a,
                    ccc: z,
                    ccs: z,
                    css: z,
                };
                // disc(θ) = (B(θ)^2 - A * C(θ)) / A^2
                let r2d = Dd::from_f64(*r2);
                let c0 = qw.len2() - r2d.sqr();
                let cc = Dd::from_f64(2.0) * qw.dot(qx);
                let cs = Dd::from_f64(2.0) * qw.dot(qy);
                let ccc = qx.len2();
                let ccs = Dd::from_f64(2.0) * qx.dot(qy);
                let css = qy.len2();

                let inv_a2 = inv_a.sqr();
                let two = Dd::from_f64(2.0);
                let disc = TrigPoly {
                    c0: (b0.sqr() - a * c0) * inv_a2,
                    cc: (two * b0 * bc - a * cc) * inv_a2,
                    cs: (two * b0 * bs - a * cs) * inv_a2,
                    ccc: (bc.sqr() - a * ccc) * inv_a2,
                    ccs: (two * bc * bs - a * ccs) * inv_a2,
                    css: (bs.sqr() - a * css) * inv_a2,
                };
                Some(AlongCurve { frame: *f1, r: *r1, mean, disc })
            }
            _ => None,
        }
    }

    /// Evaluate the point on branch `sign` (`+1.0` or `-1.0`) at angle `theta`, if `disc(theta) >= 0`.
    pub fn eval(&self, theta: f64, sign: f64) -> Option<Vec3> {
        let d = self.disc.eval(theta);
        if d.to_f64() < -1e-22 {
            return None;
        }
        let h = self.mean.eval(theta).to_f64() + sign * d.max(Dd::ZERO).sqrt().to_f64();
        let (s, c) = theta.sin_cos();
        Some(self.frame.o + (self.frame.x * c + self.frame.y * s) * self.r + self.frame.z * h)
    }

    /// Exact angles `θ ∈ (-π, π]` where the two branches meet (`disc(θ) = 0`: turning points or nodes).
    pub fn backs(&self) -> Vec<f64> {
        self.disc.roots_theta()
    }

    /// Exact minimum value of `disc(θ)` over `θ ∈ (-π, π]`, classifying whether the curve has
    /// two disconnected loops (`min > 0`, e.g. `r_B > r_A` or near-equal bridge), a true node (`min == 0`),
    /// or bounded arcs (`min < 0`). Computed via Sturm isolation of `disc'(θ) = 0`!
    pub fn min_disc(&self) -> f64 {
        // d/dθ [c0 + cc cos + cs sin + ccc cos^2 + ccs cos sin + css sin^2]
        // = -cc sin + cs cos + ccs (cos^2 - sin^2) + 2(css - ccc) cos sin
        let two = Dd::from_f64(2.0);
        let d_disc = TrigPoly {
            c0: Dd::ZERO,
            cc: self.disc.cs,
            cs: -self.disc.cc,
            ccc: self.disc.ccs,
            ccs: two * (self.disc.css - self.disc.ccc),
            css: -self.disc.ccs,
        };
        let mut best = self.disc.eval(0.0).to_f64();
        for th in d_disc.roots_theta() {
            best = best.min(self.disc.eval(th).to_f64());
        }
        best
    }

    /// Exact crossings of this curve with a plane `(plane_o, plane_n)`:
    /// returns `(theta, branch_sign, point)` sorted by `theta`.
    pub fn meets_plane(&self, plane_o: Vec3, plane_n: Vec3) -> Vec<(f64, f64, Vec3)> {
        // Plane equation: (o1 - po + r1(c x1 + s y1) + h k1) · n = 0
        // => (h - mean) * (k1·n) = -( (o1 - po)·n + r1 c (x1·n) + r1 s (y1·n) + mean * (k1·n) ) =: rhs(θ)
        // Squaring: (k1·n)^2 * disc(θ) - rhs(θ)^2 = 0 (exact trig polynomial in θ -> degree 8 poly in t = tan(θ/2)!).
        let o1 = Dd3::from_vec3(self.frame.o);
        let po = Dd3::from_vec3(plane_o);
        let n = Dd3::from_vec3(plane_n).normalize();
        let x1 = Dd3::from_vec3(self.frame.x).normalize();
        let y1 = Dd3::from_vec3(self.frame.y).normalize();
        let k1 = Dd3::from_vec3(self.frame.z).normalize();
        let kn = k1.dot(n);
        let r1d = Dd::from_f64(self.r);

        let rhs = TrigPoly {
            c0: -(o1.sub(po).dot(n) + self.mean.c0 * kn),
            cc: -(r1d * x1.dot(n) + self.mean.cc * kn),
            cs: -(r1d * y1.dot(n) + self.mean.cs * kn),
            ccc: -(self.mean.ccc * kn),
            ccs: -(self.mean.ccs * kn),
            css: -(self.mean.css * kn),
        };
        let p_rhs = rhs.half_angle_poly();
        let p_disc = self.disc.half_angle_poly();
        let t2p1 = Poly::from_coeffs(vec![Dd::ONE, Dd::ZERO, Dd::ONE]);
        let t2p1_2 = t2p1.mul(&t2p1);
        // p_rhs^2 - kn^2 * p_disc * (1 + t^2)^2 = 0
        let eq = p_rhs.mul(&p_rhs).sub(&p_disc.mul(&t2p1_2).scale(kn.sqr()));

        let mut thetas: Vec<f64> = isolate_roots(&eq, None)
            .into_iter()
            .map(|r| 2.0 * r.to_f64().atan())
            .collect();
        thetas.push(std::f64::consts::PI);
        thetas.sort_by(|a, b| a.total_cmp(b));

        let mut hits = vec![];
        for th in thetas {
            for sg in [-1.0, 1.0] {
                if let Some(p) = self.eval(th, sg) {
                    let dist = (p - plane_o).dot(plane_n.normalize()).abs();
                    if dist < 1e-10 * (1.0 + p.len()) {
                        if !hits.iter().any(|&(_, _, q): &(f64, f64, Vec3)| p.dist(q) < 1e-9) {
                            hits.push((th, sg, p));
                        }
                    }
                }
            }
        }
        hits
    }
}

/// Surface distance for cylinder / sphere verification.
fn surf_off(s: &Surface, p: Vec3) -> f64 {
    match s {
        Surface::Cylinder { frame, r } => ((p - frame.o).reject(frame.z)).len() - r,
        Surface::Sphere { frame, r } => (p - frame.o).len() - r,
        _ => 0.0,
    }
}

/// Exact algebraic SSI fallback for near-tangent Cylinder × Cylinder and Cylinder × Sphere
/// closed-loop bridges (where `family` returns `None` because the two branches do not quite
/// touch at a node, yet pass within 2% of the cylinder radius where marching risks hopping
/// between branches).
pub fn solve_ss_curves(s1: &Surface, s2: &Surface, tol: f64) -> Option<Vec<SsCurve>> {
    let (cyl, other, r_cyl) = match (s1, s2) {
        (Surface::Cylinder { frame: f1, r: r1 }, Surface::Cylinder { frame: f2, r: r2 }) => {
            let n = f1.z.cross(f2.z);
            let n_len = n.len();
            if n_len < 0.05 {
                return None;
            }
            let (r_small, r_big, f_small, f_big, pair) = if r1 <= r2 {
                (*r1, *r2, f1, f2, (s1, s2))
            } else {
                (*r2, *r1, f2, f1, (s2, s1))
            };
            // Fast 5-ns f64 pre-filter: a near-tangent closed-loop bridge requires
            // 0 <= r_big - (delta + r_small) <= ~0.02 * r_small (with generous margin).
            let delta = (f_small.o - f_big.o).dot(n / n_len).abs();
            let gap = r_big - (delta + r_small);
            if !(gap >= -1e-4 * r_small && gap <= 0.05 * r_small) {
                return None;
            }
            (pair.0, pair.1, r_small)
        }
        (Surface::Cylinder { frame: fc, r: rc }, Surface::Sphere { frame: fs, r: rs })
        | (Surface::Sphere { frame: fs, r: rs }, Surface::Cylinder { frame: fc, r: rc }) => {
            let w = fs.o - fc.o;
            let sigma = (w - fc.z * w.dot(fc.z)).len();
            let gap = *rs - (sigma + *rc);
            if !(gap >= -1e-4 * *rc && gap <= 0.05 * *rc) {
                return None;
            }
            if matches!(s1, Surface::Cylinder { .. }) { (s1, s2, *rc) } else { (s2, s1, *rc) }
        }
        _ => return None,
    };

    let curve = AlongCurve::from_surfaces(cyl, other)?;
    let min_d = curve.min_disc();
    // Only take over for strictly positive, near-tangent bridges (two disjoint closed loops).
    if !(min_d > 0.0 && min_d.sqrt() <= 0.02 * r_cyl) {
        return None;
    }

    let mut out = Vec::with_capacity(2);
    for sign in [-1.0, 1.0] {
        // Start with 64 uniform intervals on [0, 2π], then refine only intervals where
        // the fitted cubic B-spline deviates from either surface by more than 0.5 * tol.
        let base_n = 64usize;
        let mut thetas: Vec<f64> = (0..=base_n)
            .map(|k| std::f64::consts::TAU * (k as f64) / (base_n as f64))
            .collect();
        let mut pts: Vec<Vec3> = Vec::with_capacity(base_n + 1);
        for &th in &thetas {
            pts.push(curve.eval(th, sign)?);
        }
        if let Some(first) = pts.first().copied() {
            if let Some(last) = pts.last_mut() {
                *last = first;
            }
        }

        let mut fitted = None;
        for _ in 0..8 {
            if ck_core::budget::poll() {
                return None; // out of time: the old path decides
            }
            let bs = interpolate(&pts, 3, Param::ChordLength).ok()?;
            // Compute the chord-length parameter of each data point to match Param::ChordLength.
            let mut chord = vec![0.0_f64; pts.len()];
            for i in 1..pts.len() {
                chord[i] = chord[i - 1] + pts[i].dist(pts[i - 1]);
            }
            let total_len = *chord.last()?;
            if total_len <= 1e-15 {
                return None;
            }
            let (lo, hi) = (bs.knots[0], *bs.knots.last()?);
            let mut worst = 0.0_f64;
            let mut split = vec![false; pts.len() - 1];
            for i in 0..(pts.len() - 1) {
                let s = 0.5 * (chord[i] + chord[i + 1]) / total_len;
                let p = bs.eval(lo + (hi - lo) * s);
                let d = surf_off(s1, p).abs().max(surf_off(s2, p).abs());
                worst = worst.max(d);
                if d > 0.5 * tol && (thetas[i + 1] - thetas[i]) > 1e-10 {
                    split[i] = true;
                }
            }
            if worst <= tol {
                fitted = Some((pts, bs));
                break;
            }
            if thetas.len() >= 1024 || !split.iter().any(|&b| b) {
                if worst <= 2.0 * tol {
                    fitted = Some((pts, bs));
                }
                break;
            }
            let mut next_th = Vec::with_capacity(thetas.len() + 32);
            let mut next_pt = Vec::with_capacity(pts.len() + 32);
            for i in 0..(thetas.len() - 1) {
                next_th.push(thetas[i]);
                next_pt.push(pts[i]);
                if split[i] {
                    let tm = 0.5 * (thetas[i] + thetas[i + 1]);
                    next_th.push(tm);
                    next_pt.push(curve.eval(tm, sign)?);
                }
            }
            next_th.push(*thetas.last()?);
            next_pt.push(*pts.last()?);
            thetas = next_th;
            pts = next_pt;
        }
        let (pts, bs) = fitted?;
        let dev = pts
            .iter()
            .map(|&p| surf_off(s1, p).abs().max(surf_off(s2, p).abs()))
            .fold(0.0_f64, f64::max);
        if dev > 2.0 * tol {
            return None;
        }
        out.push(SsCurve::Fitted { pts, curve: Curve::BSpline(bs), closed: true });
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_cylinders_near_equal_radii_resolved_exactly() {
        // Cylinder r=2 along Z vs crossing cylinder r=1.999999 along X (the classic K6 bug!)
        // Wait: on cylinder 2 (r=1.999999 along X), cylinder 1 (r=2 along Z) encloses it with a real bridge:
        // disc(θ) = r1^2 - r2^2 sin^2 θ >= 2^2 - 1.999999^2 = 3.999999e-6 > 0!
        let c_small = Surface::Cylinder {
            frame: Frame { o: Vec3::ZERO, x: Vec3::Y, y: Vec3::Z, z: Vec3::X },
            r: 1.999999,
        };
        let c_big = Surface::Cylinder {
            frame: Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z },
            r: 2.0,
        };
        let curve = AlongCurve::from_surfaces(&c_small, &c_big).unwrap();
        let min_d = curve.min_disc();
        let exact = 2.0_f64 * 2.0 - 1.999999_f64 * 1.999999;
        assert!((min_d - exact).abs() < 1e-15, "min_disc={min_d} vs exact={exact}");
        assert!(curve.backs().is_empty(), "two disjoint closed loops must have 0 turning points");

        // Exact Steinmetz node (r1 = r2 = 2): min_disc == 0, 2 exact nodes at θ = ±π/2!
        let c_eq = Surface::Cylinder {
            frame: Frame { o: Vec3::ZERO, x: Vec3::Y, y: Vec3::Z, z: Vec3::X },
            r: 2.0,
        };
        let node_curve = AlongCurve::from_surfaces(&c_eq, &c_big).unwrap();
        assert!(node_curve.min_disc().abs() < 1e-24);
        assert_eq!(node_curve.backs().len(), 2);

        // End-to-end SSI fallback produces 2 exact closed curves for the near-tangent bridge
        let fitted = solve_ss_curves(&c_small, &c_big, 1e-6).expect("near-tangent bridge solved");
        assert_eq!(fitted.len(), 2);
        for c in &fitted {
            match c {
                SsCurve::Fitted { pts, closed, .. } => {
                    assert!(*closed);
                    for &p in pts {
                        assert!(surf_off(&c_small, p).abs() < 1e-6);
                        assert!(surf_off(&c_big, p).abs() < 1e-6);
                    }
                }
                _ => panic!("expected Fitted closed curve"),
            }
        }
    }

    #[test]
    fn near_tangent_bridge_solves_in_bounded_time() {
        let a = Surface::Cylinder { frame: Frame { o: Vec3::ZERO, x: Vec3::Y, y: Vec3::Z, z: Vec3::X }, r: 1.99 };
        let b = Surface::Cylinder { frame: Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, r: 2.0 };
        let t = std::time::Instant::now();
        for _ in 0..20 {
            let _ = solve_ss_curves(&a, &b, 1e-6);
        }
        assert!(t.elapsed().as_secs_f64() < 20.0, "20 solves took {:?}", t.elapsed());
        // parallel axes never enter this path
        let p = Surface::Cylinder { frame: Frame { o: Vec3::new(9.999999, 0.0, 0.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, r: 5.0 };
        let q = Surface::Cylinder { frame: Frame::identity(), r: 5.0 };
        assert!(solve_ss_curves(&p, &q, 1e-6).is_none());
    }

    #[test]
    fn gap_prefilter_passes_what_the_gate_accepts_and_rejects_the_impossible() {
        let z_cyl = |r: f64| Surface::Cylinder { frame: Frame::identity(), r };
        // cylinder / sphere, the axis through the centre: disc = rs^2 - rc^2 = 2e-4, sqrt 0.014 <= 0.02 rc: accepted
        let tight = Surface::Sphere { frame: Frame::identity(), r: 1.0001 };
        assert!(solve_ss_curves(&z_cyl(1.0), &tight, 1e-6).is_some(), "a near-tangent bridge passes the pre-filter and the gate");
        assert!(solve_ss_curves(&tight, &z_cyl(1.0), 1e-6).is_some(), "in either argument order");
        // far from tangent (gap = 0.5 rc, or a sphere inside the cylinder): rejected, as the gate would
        assert!(solve_ss_curves(&z_cyl(1.0), &Surface::Sphere { frame: Frame::identity(), r: 1.5 }, 1e-6).is_none());
        assert!(solve_ss_curves(&z_cyl(1.0), &Surface::Sphere { frame: Frame::identity(), r: 0.5 }, 1e-6).is_none());
        // two perpendicular cylinders, radii 10 and 1 through one point: gap = 9
        let x_cyl = Surface::Cylinder { frame: Frame { o: Vec3::ZERO, x: Vec3::Y, y: Vec3::Z, z: Vec3::X }, r: 10.0 };
        assert!(solve_ss_curves(&z_cyl(1.0), &x_cyl, 1e-6).is_none());
    }

    #[test]
    fn viviani_meets_plane_exactly() {
        // Classic Viviani curve: sphere r=2 at origin, cylinder r=1 centered at (1, 0, 0) along Z.
        // Meets plane z = 1 at x = 2 - z^2/2? Wait: x^2 + y^2 + z^2 = 4 and (x-1)^2 + y^2 = 1 => 2x = 4 - z^2 => x = 1.5, y = ±sqrt(0.75)
        let cyl = Surface::Cylinder {
            frame: Frame { o: Vec3::new(1.0, 0.0, 0.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z },
            r: 1.0,
        };
        let sph = Surface::Sphere { frame: Frame::identity(), r: 2.0 };
        let curve = AlongCurve::from_surfaces(&cyl, &sph).unwrap();
        let hits = curve.meets_plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z);
        assert_eq!(hits.len(), 2, "hits={hits:?}");
        for (_, _, p) in hits {
            assert!((p.x - 1.5).abs() < 1e-12);
            assert!((p.y.abs() - 0.75_f64.sqrt()).abs() < 1e-12);
            assert!((p.z - 1.0).abs() < 1e-12);
        }
    }
}
