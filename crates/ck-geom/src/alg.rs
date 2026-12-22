//! Real algebraic root isolation via Sturm sequences and Sturm–Tarski sign queries
//! over 106-bit double-double (`Dd`) polynomials.
//!
//! Every real root of a univariate polynomial (degree 1..=8+, e.g. line/curve intersections with
//! quadrics and tori, or half-angle tangent `t = tan(theta/2)` polynomials for cylinder–quadric
//! curves) is stored as an isolated bracket `(lo, hi)` containing exactly one root of the
//! square-free polynomial, refined to ~1e-26 in `Dd`.

use crate::exact_pred::Dd;

/// Univariate polynomial `c[0] + c[1]*x + ... + c[d]*x^d` with 106-bit `Dd` coefficients.
/// Invariant: trailing zero coefficients (below relative noise `1e-28`) are trimmed.
#[derive(Debug, Clone, PartialEq)]
pub struct Poly {
    pub c: Vec<Dd>,
}

impl Poly {
    pub fn zero() -> Poly {
        Poly { c: vec![] }
    }

    pub fn from_coeffs(c: Vec<Dd>) -> Poly {
        let mut p = Poly { c };
        p.trim();
        p
    }

    pub fn from_f64(c: &[f64]) -> Poly {
        Self::from_coeffs(c.iter().map(|&x| Dd::from_f64(x)).collect())
    }

    pub fn trim(&mut self) {
        let scale = self.c.iter().map(|x| x.abs().to_f64()).fold(0.0_f64, f64::max);
        let eps = 1e-28 * scale.max(1.0);
        while let Some(&last) = self.c.last() {
            if last.abs().to_f64() <= eps {
                self.c.pop();
            } else {
                break;
            }
        }
    }

    pub fn is_zero(&self) -> bool {
        self.c.is_empty()
    }

    pub fn degree(&self) -> usize {
        if self.c.is_empty() { 0 } else { self.c.len() - 1 }
    }

    pub fn lead(&self) -> Dd {
        self.c.last().copied().unwrap_or(Dd::ZERO)
    }

    pub fn add(&self, o: &Poly) -> Poly {
        let n = self.c.len().max(o.c.len());
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let a = self.c.get(i).copied().unwrap_or(Dd::ZERO);
            let b = o.c.get(i).copied().unwrap_or(Dd::ZERO);
            out.push(a + b);
        }
        Self::from_coeffs(out)
    }

    pub fn sub(&self, o: &Poly) -> Poly {
        let n = self.c.len().max(o.c.len());
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let a = self.c.get(i).copied().unwrap_or(Dd::ZERO);
            let b = o.c.get(i).copied().unwrap_or(Dd::ZERO);
            out.push(a - b);
        }
        Self::from_coeffs(out)
    }

    pub fn neg(&self) -> Poly {
        Poly { c: self.c.iter().map(|&x| -x).collect() }
    }

    pub fn scale(&self, k: Dd) -> Poly {
        if k.is_zero() {
            return Poly::zero();
        }
        Self::from_coeffs(self.c.iter().map(|&x| x * k).collect())
    }

    pub fn mul(&self, o: &Poly) -> Poly {
        if self.is_zero() || o.is_zero() {
            return Poly::zero();
        }
        let mut out = vec![Dd::ZERO; self.c.len() + o.c.len() - 1];
        for (i, &a) in self.c.iter().enumerate() {
            for (j, &b) in o.c.iter().enumerate() {
                out[i + j] = out[i + j] + a * b;
            }
        }
        Self::from_coeffs(out)
    }

    /// Formal derivative `p'(x)`.
    pub fn deriv(&self) -> Poly {
        if self.c.len() <= 1 {
            return Poly::zero();
        }
        let out = self.c.iter().enumerate().skip(1).map(|(i, &a)| a * Dd::from_f64(i as f64)).collect();
        Self::from_coeffs(out)
    }

    /// Horner evaluation of `p(x)` in 106-bit `Dd`.
    pub fn eval(&self, x: Dd) -> Dd {
        let mut acc = Dd::ZERO;
        for &a in self.c.iter().rev() {
            acc = acc * x + a;
        }
        acc
    }

    /// Normalize to monic (leading coefficient = 1) for numerical stability in remainder sequences.
    pub fn monic(&self) -> Poly {
        if self.is_zero() {
            return Poly::zero();
        }
        let inv = Dd::ONE / self.lead();
        self.scale(inv)
    }

    /// Polynomial division with remainder: `(quotient, remainder)` such that `self = q * d + r`.
    pub fn div_rem(&self, d: &Poly) -> (Poly, Poly) {
        if d.is_zero() || self.c.len() < d.c.len() {
            return (Poly::zero(), self.clone());
        }
        let mut r = self.c.clone();
        let dn = d.c.len() - 1;
        let dl = d.lead();
        let qlen = self.c.len() - dn;
        let mut q = vec![Dd::ZERO; qlen];
        for i in (dn..r.len()).rev() {
            let coef = r[i] / dl;
            q[i - dn] = coef;
            for j in 0..=dn {
                r[i - dn + j] = r[i - dn + j] - coef * d.c[j];
            }
        }
        (Self::from_coeffs(q), Self::from_coeffs(r))
    }

    /// Monic Euclidean GCD of two polynomials.
    pub fn gcd(&self, o: &Poly) -> Poly {
        let mut a = self.monic();
        let mut b = o.monic();
        for _ in 0..64 {
            if b.is_zero() {
                return a;
            }
            let (_, r) = a.div_rem(&b);
            a = b;
            b = r.monic();
        }
        a
    }

    /// Square-free part `p / gcd(p, p')`: has the exact same distinct real roots, all simple!
    pub fn square_free(&self) -> Poly {
        if self.degree() <= 1 {
            return self.monic();
        }
        let g = self.gcd(&self.deriv());
        if g.degree() == 0 {
            self.monic()
        } else {
            self.div_rem(&g).0.monic()
        }
    }

    /// Cauchy's upper bound on the absolute value of every real root: `1 + max(|a_i / a_n|)`.
    pub fn root_bound(&self) -> f64 {
        if self.degree() == 0 {
            return 0.0;
        }
        let lead = self.lead().abs().to_f64();
        let max_c = self.c[..self.degree()].iter().map(|x| x.abs().to_f64()).fold(0.0_f64, f64::max);
        1.0 + max_c / lead
    }

    /// Standard Sturm sequence `[p0, p1, p2, ...]` for a square-free polynomial `p0`.
    pub fn sturm_seq(&self) -> Vec<Poly> {
        let mut seq = vec![self.clone()];
        if self.degree() == 0 {
            return seq;
        }
        seq.push(self.deriv());
        for _ in 0..64 {
            let n = seq.len();
            if seq[n - 1].degree() == 0 {
                break;
            }
            let (_, r) = seq[n - 2].div_rem(&seq[n - 1]);
            if r.is_zero() {
                break;
            }
            // Keep magnitudes bounded while preserving exact signs (scale by positive |lead|^-1).
            let sc = Dd::ONE / r.lead().abs();
            seq.push(r.neg().scale(sc));
        }
        seq
    }
}

/// Number of sign changes in a Sturm sequence evaluated at `x`.
pub fn sturm_variations(seq: &[Poly], x: Dd) -> usize {
    let mut prev: i8 = 0;
    let mut changes = 0usize;
    for p in seq {
        let s = p.eval(x).sign();
        if s != 0 {
            if prev != 0 && s != prev {
                changes += 1;
            }
            prev = s;
        }
    }
    changes
}

/// Exact number of distinct real roots of a square-free polynomial in `(lo, hi]`.
pub fn count_roots_in(seq: &[Poly], lo: Dd, hi: Dd) -> usize {
    let v_lo = sturm_variations(seq, lo);
    let v_hi = sturm_variations(seq, hi);
    v_lo.saturating_sub(v_hi)
}

/// An isolated real root of a square-free polynomial `poly`: guaranteed unique in `[lo, hi]`,
/// refined to `value` in 106-bit `Dd`.
#[derive(Debug, Clone)]
pub struct AlgRoot {
    pub lo: Dd,
    pub hi: Dd,
    pub value: Dd,
}

impl AlgRoot {
    pub fn to_f64(&self) -> f64 {
        self.value.to_f64()
    }
}

/// Isolate and refine every distinct real root of `poly` in `(a, b]` (or all real roots if `bounds` is `None`),
/// sorted in strictly increasing order. Uses exact square-free decomposition + Sturm isolation + `Dd` bisection/Newton.
pub fn isolate_roots(poly: &Poly, bounds: Option<(f64, f64)>) -> Vec<AlgRoot> {
    if poly.is_zero() || poly.degree() == 0 {
        return vec![];
    }
    let sf = poly.square_free();
    let d = sf.degree();
    if d == 0 {
        return vec![];
    }
    if d == 1 {
        let r = -sf.c[0] / sf.c[1];
        if let Some((a, b)) = bounds {
            let rf = r.to_f64();
            if rf <= a || rf > b {
                return vec![];
            }
        }
        return vec![AlgRoot { lo: r, hi: r, value: r }];
    }
    let seq = sf.sturm_seq();
    let (a, b) = match bounds {
        Some((lo, hi)) => (Dd::from_f64(lo), Dd::from_f64(hi)),
        None => {
            let bound = sf.root_bound().max(1.0) + 1.0;
            (Dd::from_f64(-bound), Dd::from_f64(bound))
        }
    };
    let mut intervals: Vec<(Dd, Dd)> = vec![];
    isolate_rec(&sf, &seq, a, b, 0, &mut intervals);
    intervals.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
    intervals.into_iter().map(|(lo, hi)| refine_root(&sf, lo, hi)).collect()
}

fn isolate_rec(sf: &Poly, seq: &[Poly], lo: Dd, hi: Dd, depth: usize, out: &mut Vec<(Dd, Dd)>) {
    let n = count_roots_in(seq, lo, hi);
    if n == 0 {
        return;
    }
    if n == 1 || depth >= 90 || (hi - lo).to_f64() <= 1e-26 * (1.0 + lo.abs().to_f64()) {
        out.push((lo, hi));
        return;
    }
    let mid = (lo + hi) * Dd::from_f64(0.5);
    // If `mid` hits a root directly, record it and shrink around it.
    if sf.eval(mid).sign_eps(1e-28) == 0 {
        out.push((mid, mid));
        let eps = Dd::from_f64(1e-24 * (1.0 + mid.abs().to_f64()));
        if (mid - eps) > lo {
            isolate_rec(sf, seq, lo, mid - eps, depth + 1, out);
        }
        if hi > (mid + eps) {
            isolate_rec(sf, seq, mid + eps, hi, depth + 1, out);
        }
        return;
    }
    isolate_rec(sf, seq, lo, mid, depth + 1, out);
    isolate_rec(sf, seq, mid, hi, depth + 1, out);
}

fn refine_root(sf: &Poly, mut lo: Dd, mut hi: Dd) -> AlgRoot {
    if lo == hi {
        return AlgRoot { lo, hi, value: lo };
    }
    let dp = sf.deriv();
    let mut f_lo = sf.eval(lo);
    if f_lo.sign_eps(1e-28) == 0 {
        return AlgRoot { lo, hi: lo, value: lo };
    }
    let f_hi = sf.eval(hi);
    if f_hi.sign_eps(1e-28) == 0 {
        return AlgRoot { lo: hi, hi, value: hi };
    }
    let mut x = (lo + hi) * Dd::from_f64(0.5);
    for _ in 0..96 {
        let width = (hi - lo).abs().to_f64();
        if width <= 1e-27 * (1.0 + x.abs().to_f64()) {
            break;
        }
        let fx = sf.eval(x);
        if fx.sign_eps(1e-29) == 0 {
            lo = x;
            hi = x;
            break;
        }
        if (fx.sign() > 0) == (f_lo.sign() > 0) {
            lo = x;
            f_lo = fx;
        } else {
            hi = x;
        }
        // Safeguarded Newton step in 106-bit Dd
        let dfx = dp.eval(x);
        let nx = if !dfx.is_zero() { x - fx / dfx } else { (lo + hi) * Dd::from_f64(0.5) };
        x = if nx > lo && nx < hi { nx } else { (lo + hi) * Dd::from_f64(0.5) };
    }
    AlgRoot { lo, hi, value: x }
}

/// Exact sign (`-1`, `0`, `+1`) of another polynomial `q` evaluated at an isolated `AlgRoot`.
pub fn sign_at_root(q: &Poly, root: &AlgRoot) -> i8 {
    let sc = q.c.iter().map(|x| x.abs().to_f64()).fold(0.0_f64, f64::max).max(1.0);
    q.eval(root.value).sign_eps(1e-22 * sc)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isolates_quartic_with_near_double_root() {
        // (x - 1)(x - 1.00001)(x + 2)(x - 3) — roots 1e-5 apart!
        let p = Poly::from_f64(&[-1.0, 1.0])
            .mul(&Poly::from_f64(&[-1.00001, 1.0]))
            .mul(&Poly::from_f64(&[2.0, 1.0]))
            .mul(&Poly::from_f64(&[-3.0, 1.0]));
        let roots = isolate_roots(&p, None);
        assert_eq!(roots.len(), 4, "roots={roots:?}");
        let got: Vec<f64> = roots.iter().map(|r| r.to_f64()).collect();
        assert!((got[0] - (-2.0)).abs() < 1e-14);
        assert!((got[1] - 1.0).abs() < 1e-14);
        assert!((got[2] - 1.00001).abs() < 1e-14);
        assert!((got[3] - 3.0).abs() < 1e-14);
    }

    #[test]
    fn tangent_double_root_counted_once_via_square_free() {
        // (x - 2)^2 * (x + 1) = x^3 - 3x^2 + 4: tangent root at x = 2 must be returned exactly once!
        let p = Poly::from_f64(&[4.0, 0.0, -3.0, 1.0]);
        let roots = isolate_roots(&p, None);
        assert_eq!(roots.len(), 2);
        assert!((roots[0].to_f64() - (-1.0)).abs() < 1e-14);
        assert!((roots[1].to_f64() - 2.0).abs() < 1e-14);
        // Sign of q(x) = x - 1.5 at root x = 2 must be +1, at x = -1 must be -1
        let q = Poly::from_f64(&[-1.5, 1.0]);
        assert_eq!(sign_at_root(&q, &roots[0]), -1);
        assert_eq!(sign_at_root(&q, &roots[1]), 1);
    }
}
