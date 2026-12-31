//! The joint equations' matrix J taken apart once: a pivoted QR of its transpose, then a QR of the triangle, so
//! that solving, joint forces and the motions the joints leave free all come from it without damping.

/// One Householder reflector on the entries from `from`.
struct Reflector {
    from: usize,
    v: Vec<f64>,
    beta: f64,
}

impl Reflector {
    /// Turns `x[from..]` into a multiple of the first axis; `None` when it is already nothing.
    fn new(x: &[f64], from: usize) -> Option<(Reflector, f64)> {
        let tail = x.get(from..)?;
        let norm = tail.iter().map(|a| a * a).sum::<f64>().sqrt();
        if norm == 0.0 {
            return None;
        }
        let mut v = tail.to_vec();
        let alpha = if v[0] > 0.0 { -norm } else { norm };
        v[0] -= alpha;
        let beta = 2.0 / v.iter().map(|a| a * a).sum::<f64>();
        Some((Reflector { from, v, beta }, alpha))
    }

    fn apply(&self, x: &mut [f64]) {
        let tail = &mut x[self.from..];
        let s = self.beta * self.v.iter().zip(tail.iter()).map(|(a, b)| a * b).sum::<f64>();
        tail.iter_mut().zip(&self.v).for_each(|(t, v)| *t -= s * v);
    }
}

pub(crate) struct Factor {
    /// Coordinates (columns of J).
    n: usize,
    rank: usize,
    /// Reflectors of J transposed, in pivot order.
    q1: Vec<Reflector>,
    /// The equation that pivot position `i` came from.
    order: Vec<usize>,
    /// Reflectors and triangle (by columns) of the transposed first triangle.
    q2: Vec<Reflector>,
    r2: Vec<Vec<f64>>,
}

impl Factor {
    /// `equations`: the rows of J, each `n` long. The rank drops those that add less than 1e-9 of the largest.
    pub(crate) fn new(mut a: Vec<Vec<f64>>, n: usize) -> Factor {
        let m = a.len();
        let size = |c: &[f64], from: usize| c[from..].iter().map(|x| x * x).sum::<f64>();
        let least = a.iter().fold(0.0, |w: f64, c| w.max(size(c, 0))).sqrt() * 1e-9;
        let mut order: Vec<usize> = (0..m).collect();
        let mut q1 = Vec::new();
        for k in 0..n.min(m) {
            let Some((p, left)) = (k..m).map(|j| (j, size(&a[j], k))).max_by(|x, y| x.1.total_cmp(&y.1)) else { break };
            if left.sqrt() <= least {
                break;
            }
            a.swap(k, p);
            order.swap(k, p);
            let Some((h, alpha)) = Reflector::new(&a[k], k) else { break };
            a[k][k] = alpha;
            a[k][k + 1..].fill(0.0);
            a[k + 1..].iter_mut().for_each(|c| h.apply(c));
            q1.push(h);
        }
        let rank = q1.len();
        // the columns of the triangle's transpose are its rows
        let mut t: Vec<Vec<f64>> = (0..rank).map(|i| (0..m).map(|j| a[j][i]).collect()).collect();
        let mut q2 = Vec::new();
        for k in 0..rank {
            let Some((h, alpha)) = Reflector::new(&t[k], k) else { break };
            t[k][k] = alpha;
            t[k][k + 1..].fill(0.0);
            t[k + 1..].iter_mut().for_each(|c| h.apply(c));
            q2.push(h);
        }
        Factor { n, rank, q1, order, q2, r2: t }
    }

    /// The rank, and the smallest pivot kept over the largest (about the inverse of the condition number); 1 with
    /// no equations.
    pub(crate) fn conditioning(&self) -> (usize, f64) {
        let pivots = (0..self.q2.len()).map(|i| self.r2[i][i].abs());
        let largest = pivots.clone().fold(0.0, f64::max);
        let least = if largest > 0.0 { pivots.fold(largest, f64::min) / largest } else { 1.0 };
        (self.rank, least)
    }

    /// The smallest `x` with J x = `c` (least squares where redundant equations disagree).
    pub(crate) fn solve(&self, c: &[f64]) -> Vec<f64> {
        let mut y: Vec<f64> = self.order.iter().map(|&i| c[i]).collect();
        self.q2.iter().for_each(|h| h.apply(&mut y));
        let mut x = vec![0.0; self.n];
        for i in (0..self.q2.len()).rev() {
            let s: f64 = (i + 1..self.q2.len()).map(|j| self.r2[j][i] * x[j]).sum();
            x[i] = (y[i] - s) / self.r2[i][i];
        }
        self.q1.iter().rev().for_each(|h| h.apply(&mut x));
        x
    }

    /// The smallest joint forces `l` that bring `q` + J' `l` as near to zero as any can.
    pub(crate) fn forces(&self, q: &[f64]) -> Vec<f64> {
        let mut p = q.to_vec();
        self.q1.iter().for_each(|h| h.apply(&mut p));
        let mut y = vec![0.0; self.order.len()];
        for i in 0..self.q2.len() {
            let s: f64 = (0..i).map(|j| self.r2[i][j] * y[j]).sum();
            y[i] = (-p[i] - s) / self.r2[i][i];
        }
        self.q2.iter().rev().for_each(|h| h.apply(&mut y));
        let mut out = vec![0.0; self.order.len()];
        self.order.iter().zip(y).for_each(|(&i, v)| out[i] = v);
        out
    }

    /// An orthonormal basis of the motions that keep every equation.
    pub(crate) fn free(&self) -> Vec<Vec<f64>> {
        (self.rank..self.n)
            .map(|k| {
                let mut x = vec![0.0; self.n];
                x[k] = 1.0;
                self.q1.iter().rev().for_each(|h| h.apply(&mut x));
                x
            })
            .collect()
    }
}
