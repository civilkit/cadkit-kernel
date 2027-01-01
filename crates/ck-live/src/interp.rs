//! Interpolation in the path parameter: Lagrange weights, divided differences and the error estimate.
//!
//! With `m` samples `x_0..x_{m-1}` of a value `f`, the polynomial through all of them and the one that leaves out `x_k`
//! differ at `s` by exactly `f[x_0..x_{m-1}] * prod_{i != k} (s - x_i)`. So one pass over the values (the largest top divided
//! difference, `dd`) gives the disagreement at every `s`: a third sample is what tells a straight line from a curve.

/// Weights of the polynomial through `xs`, at `s` (they sum to 1).
pub fn weights(xs: &[f64], s: f64) -> Vec<f64> {
    (0..xs.len())
        .map(|i| (0..xs.len()).filter(|&j| j != i).map(|j| (s - xs[j]) / (xs[i] - xs[j])).product())
        .collect()
}

/// How much the last digits of the samples weigh at `s`: the polynomial through `xs` multiplies them by up to this. Large where `s` is far
/// from samples that lie close together.
pub fn amplifies(xs: &[f64], s: f64) -> f64 {
    weights(xs, s).iter().map(|w| w.abs()).sum()
}

/// Coefficients of the top divided difference `f[x_0..x_{m-1}] = sum c_i f(x_i)`.
pub fn dd_coeffs(xs: &[f64]) -> Vec<f64> {
    (0..xs.len()).map(|i| 1.0 / (0..xs.len()).filter(|&j| j != i).map(|j| xs[i] - xs[j]).product::<f64>()).collect()
}

/// How far the polynomial through `xs` and the one without its farthest sample are apart at `s`, given the divided difference.
pub fn estimate(xs: &[f64], s: f64, dd: f64) -> f64 {
    let far = (0..xs.len()).max_by(|&a, &b| (xs[a] - s).abs().total_cmp(&(xs[b] - s).abs())).unwrap_or(0);
    dd * (0..xs.len()).filter(|&i| i != far).map(|i| (s - xs[i]).abs()).product::<f64>()
}

/// Samples whose places add up to less than this off the middle of their span (in spans) lie evenly.
const EVEN: f64 = 0.08;

/// How far apart polynomials through the samples `xs` are at `s`: how far off the best one may be. `dd(a, b)` is the top divided
/// difference over the samples `a..b`.
///
/// The top difference alone is blind when the samples lie evenly about their middle: that of an even motion over 4 of them, or an odd one over
/// 3 or 5, is nothing by symmetry (0, 1/2 and 1 do not tell a tangent from a straight line). Then the two windows with one sample less have to
/// agree too, and three samples say nothing. `strict` asks the smaller windows always.
pub fn disagreement(xs: &[f64], s: f64, strict: bool, mut dd: impl FnMut(usize, usize) -> f64) -> f64 {
    let m = xs.len();
    if m < 3 {
        return f64::INFINITY;
    }
    let (mid, span) = (0.5 * (xs[0] + xs[m - 1]), xs[m - 1] - xs[0]);
    let odd = xs.iter().map(|x| x - mid).sum::<f64>().abs() / span;
    let top = estimate(xs, s, dd(0, m).abs());
    let even = !(odd >= EVEN);
    if even && m == 3 {
        return f64::INFINITY;
    }
    // (nearly even: the next term shows in the difference by that much less)
    let top = if even { top } else { top * (0.5 / odd).max(1.0) };
    if !even && !(strict && m > 3) {
        return top;
    }
    let less = |a: usize, b: usize, d: f64| estimate(&xs[a..b], s, d.abs());
    top.max(less(0, m - 1, dd(0, m - 1))).max(less(1, m, dd(1, m)))
}

/// The `m` consecutive entries of the sorted `xs` (within `lo..hi`) that lie closest around `s`.
pub fn window(xs: &[f64], lo: usize, hi: usize, s: f64, m: usize) -> (usize, usize) {
    let m = m.min(hi - lo);
    // the two around `s` first, then whichever neighbour is nearer
    let mut a = xs[lo..hi].iter().position(|&x| x > s).map_or(hi, |p| lo + p);
    let mut b = a;
    while b - a < m {
        let left = if a > lo { s - xs[a - 1] } else { f64::INFINITY };
        let right = if b < hi { xs[b] - s } else { f64::INFINITY };
        // (one on each side before a second on either)
        if b < hi && (a == lo || right <= left && a < b || (a == b && right <= left) || (b - a == 1 && xs[a] <= s)) {
            b += 1;
        } else {
            a -= 1;
        }
    }
    (a, b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cubic_is_exact_with_four_samples_and_the_estimate_is_the_gap() {
        let f = |x: f64| 2.0 - x + 0.5 * x * x + 0.25 * x * x * x;
        let xs = [0.0, 1.0, 2.5, 4.0];
        let v = |xs: &[f64], s: f64| weights(xs, s).iter().zip(xs).map(|(w, &x)| w * f(x)).sum::<f64>();
        for s in [0.3, 1.7, 3.9] {
            assert!((v(&xs, s) - f(s)).abs() < 1e-12);
        }
        let dd: f64 = dd_coeffs(&xs).iter().zip(&xs).map(|(c, &x)| c * f(x)).sum();
        assert!((dd - 0.25).abs() < 1e-12);
        // farthest from 0.3 is 4.0
        assert!((estimate(&xs, 0.3, dd) - (v(&xs[..3], 0.3) - f(0.3)).abs()).abs() < 1e-12);
    }

    #[test]
    fn even_samples_do_not_hide_a_curve() {
        let off = |xs: &[f64], s: f64, f: fn(f64) -> f64| {
            disagreement(xs, s, false, |a, b| dd_coeffs(&xs[a..b]).iter().zip(&xs[a..b]).map(|(c, &x)| c * f(x)).sum())
        };
        let sets: [&[f64]; 5] = [&[-1.0, 0.0, 1.0], &[-1.0, -0.5, 0.5, 1.0], &[-1.0, -0.5, 0.0, 0.5, 1.0], &[-1.0, 0.001, 1.0], &[-1.0, -0.2, 1.0]];
        for xs in sets {
            for f in [f64::tan as fn(f64) -> f64, |x| (1.0 + x * x).sqrt(), |x| x * x * x, f64::exp] {
                let real = (weights(xs, 0.3).iter().zip(xs).map(|(w, &x)| w * f(x)).sum::<f64>() - f(0.3)).abs();
                assert!(off(xs, 0.3, f) >= 0.2 * real, "{xs:?} {real}");
            }
        }
        // a straight line is one as soon as the samples can tell
        for xs in &sets[1..3] {
            assert!(off(xs, 0.3, |x| 3.0 - x) < 1e-14);
        }
        assert!(off(sets[4], 0.3, |x| 3.0 - x) < 1e-14 && off(sets[0], 0.3, |x| 3.0 - x) == f64::INFINITY);
    }

    #[test]
    fn windows_straddle() {
        let xs = [0.0, 1.0, 2.0, 3.0, 10.0];
        assert_eq!(window(&xs, 0, 5, 2.9, 2), (2, 4));
        assert_eq!(window(&xs, 0, 5, 3.1, 2), (3, 5));
        assert_eq!(window(&xs, 0, 5, 3.1, 3), (2, 5));
        assert_eq!(window(&xs, 0, 5, -1.0, 3), (0, 3));
        assert_eq!(window(&xs, 0, 5, 11.0, 2), (3, 5));
        assert_eq!(window(&xs, 1, 3, 0.5, 3), (1, 3));
    }
}
