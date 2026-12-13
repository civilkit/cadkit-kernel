//! The value table of a `couple` mate: the follower's value as a function of the leader's, read off `[[leader, follower], ...]`
//! rows instead of `ratio` x leader + `offset` (a cam lobe: cam angle to rocker angle). The kernel knows nothing about cams; the
//! caller writes the rows.
//!
//! Interpolation: monotone piecewise cubic Hermite (Fritsch-Carlson, the PCHIP of the numerical libraries). Between two rows the
//! follower is the cubic Hermite polynomial through both rows with the slopes `d_k` at the rows, so the follower is C1 in the
//! leader (its velocity is continuous) and takes every row's value exactly (at `t = 0` and `t = 1` the Hermite basis is exactly
//! `1, 0, 0, 0` / `0, 0, 1, 0`). The slope at a row is the weighted harmonic mean of the two chord slopes next to it
//! (`w1 = 2h_k + h_(k-1)`, `w2 = h_k + 2h_(k-1)`, `d = (w1 + w2) / (w1 / δ_(k-1) + w2 / δ_k)`), and 0 where the chords change sign
//! or one is flat. So the curve never overshoots the rows: a flat run (a cam's base circle) stays flat, and rows that rise (fall)
//! give a curve that rises (falls) between them. Without a period the two end slopes are the one-sided three-row estimate,
//! clipped the same way (0 against the chord's sign, at most 3 x the chord).
//!
//! `period` `P` (optional, > 0): the follower repeats every `P` of the leader, `f(x + P) = f(x)`. The rows must lie within one
//! period: `last - first < P`, or `last - first = P` with the same follower value as the first row (a closing row, dropped). The
//! curve then closes from the last row to the first row + `P`, and every row's slope uses its neighbours across the wrap. A leader
//! value anywhere is first brought into `[first, first + P)`. Without a period the leader must lie within `[first, last]`.
//!
//! Inverse (the follower driven, the leader to find): only when the table has no period and its follower values strictly rise or
//! strictly fall row to row, so the curve is one-to-one over the whole table. The leader is then bracketed by the rows and found by
//! bisection, and the result is accepted only when the curve evaluated there gives the asked value back.

/// A validated table (see the module doc).
#[derive(Debug, Clone, PartialEq)]
pub struct CoupleTable {
    /// Leader values, strictly increasing (a closing row of a periodic table dropped).
    pub x: Vec<f64>,
    /// Follower values.
    pub y: Vec<f64>,
    /// Slopes at the rows (follower unit per leader unit).
    pub d: Vec<f64>,
    pub period: Option<f64>,
}

/// Fewest rows a table takes.
pub const MIN_ROWS: usize = 4;

fn sgn(v: f64) -> f64 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// Fritsch-Carlson slope at a row between the chords `(h0, s0)` (before) and `(h1, s1)` (after).
fn inner_slope(h0: f64, s0: f64, h1: f64, s1: f64) -> f64 {
    if s0 == 0.0 || s1 == 0.0 || sgn(s0) != sgn(s1) {
        return 0.0;
    }
    let (w1, w2) = (2.0 * h1 + h0, h1 + 2.0 * h0);
    (w1 + w2) / (w1 / s0 + w2 / s1)
}

/// One-sided three-row end slope (`h0, s0` the chord at the end, `h1, s1` the next one in), clipped to keep the shape.
fn end_slope(h0: f64, s0: f64, h1: f64, s1: f64) -> f64 {
    let d = ((2.0 * h0 + h1) * s0 - h0 * s1) / (h0 + h1);
    if sgn(d) != sgn(s0) {
        0.0
    } else if sgn(s0) != sgn(s1) && d.abs() > 3.0 * s0.abs() {
        3.0 * s0
    } else {
        d
    }
}

impl CoupleTable {
    /// Check and build a table from its rows and period. `Err` is a sentence naming what is wrong.
    pub fn new(rows: &[(f64, f64)], period: Option<f64>) -> Result<CoupleTable, String> {
        if let Some(p) = period {
            if !p.is_finite() {
                return Err("the period is not a finite number".into());
            }
            if p <= 0.0 {
                return Err(format!("the period must be positive (it is {p})"));
            }
        }
        if rows.len() < MIN_ROWS {
            return Err(format!("a table needs at least {MIN_ROWS} rows (it has {})", rows.len()));
        }
        for (i, (x, y)) in rows.iter().enumerate() {
            if !x.is_finite() || !y.is_finite() {
                return Err(format!("row {i} is not two finite numbers"));
            }
        }
        for i in 1..rows.len() {
            let (a, b) = (rows[i - 1].0, rows[i].0);
            if b == a {
                return Err(format!("rows {} and {i} have the same leader value {a}", i - 1));
            }
            if b < a {
                return Err(format!("the leader values must rise strictly from row to row (row {i}: {b} after {a})"));
            }
        }
        let mut x: Vec<f64> = rows.iter().map(|r| r.0).collect();
        let mut y: Vec<f64> = rows.iter().map(|r| r.1).collect();
        if let Some(p) = period {
            let span = x[x.len() - 1] - x[0];
            if span > p {
                return Err(format!("the rows span {span} of the leader, more than the period {p}"));
            }
            if span == p {
                // a closing row (the first row one period on): it must repeat the first value, and is then dropped
                if y[y.len() - 1] != y[0] {
                    return Err(format!("the last row is one period after the first but its follower value {} differs from the first row's {}", y[y.len() - 1], y[0]));
                }
                x.pop();
                y.pop();
                if x.len() < MIN_ROWS {
                    return Err(format!("a table needs at least {MIN_ROWS} rows within one period (it has {} besides the closing row)", x.len()));
                }
            }
        }
        let n = x.len();
        let d = match period {
            Some(p) => {
                // chords around the closed curve: segment k from row k to row k + 1, the last one to the first row + period
                let h: Vec<f64> = (0..n).map(|k| if k + 1 < n { x[k + 1] - x[k] } else { x[0] + p - x[n - 1] }).collect();
                let s: Vec<f64> = (0..n).map(|k| (y[(k + 1) % n] - y[k]) / h[k]).collect();
                (0..n).map(|k| { let km = (k + n - 1) % n; inner_slope(h[km], s[km], h[k], s[k]) }).collect()
            }
            None => {
                let h: Vec<f64> = (0..n - 1).map(|k| x[k + 1] - x[k]).collect();
                let s: Vec<f64> = (0..n - 1).map(|k| (y[k + 1] - y[k]) / h[k]).collect();
                let mut d = vec![0.0; n];
                d[0] = end_slope(h[0], s[0], h[1], s[1]);
                d[n - 1] = end_slope(h[n - 2], s[n - 2], h[n - 3], s[n - 3]);
                for k in 1..n - 1 {
                    d[k] = inner_slope(h[k - 1], s[k - 1], h[k], s[k]);
                }
                d
            }
        };
        if d.iter().any(|v| !v.is_finite()) {
            return Err("the rows are too close together to give a finite slope".into());
        }
        Ok(CoupleTable { x, y, d, period })
    }

    /// The leader value brought into the table's domain: `[first, first + period)` for a periodic table, else itself when within
    /// `[first, last]`; `None` outside the rows of a table without a period.
    pub fn domain(&self, v: f64) -> Option<f64> {
        if !v.is_finite() {
            return None;
        }
        let x0 = self.x[0];
        match self.period {
            Some(p) => {
                let r = (v - x0).rem_euclid(p);
                // (rem_euclid can round up to p itself)
                Some(if r >= p { x0 } else { x0 + r })
            }
            None => (v >= x0 && v <= self.x[self.x.len() - 1]).then_some(v),
        }
    }

    /// The follower value at leader value `v` (`None` outside the rows of a table without a period).
    pub fn eval(&self, v: f64) -> Option<f64> {
        let u = self.domain(v)?;
        let n = self.x.len();
        // the segment: last row at or below u (rows are strictly increasing; u >= x[0])
        let k = match self.x.binary_search_by(|a| a.partial_cmp(&u).unwrap_or(std::cmp::Ordering::Less)) {
            Ok(k) => return Some(self.y[k]),
            Err(i) => i - 1,
        };
        let (x1, y1, d1) = if k + 1 < n { (self.x[k + 1], self.y[k + 1], self.d[k + 1]) } else { (self.x[0] + self.period?, self.y[0], self.d[0]) };
        let (x0, y0, d0) = (self.x[k], self.y[k], self.d[k]);
        let h = x1 - x0;
        let t = (u - x0) / h;
        let (t2, t3) = (t * t, t * t * t);
        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;
        Some(h00 * y0 + h10 * h * d0 + h01 * y1 + h11 * h * d1)
    }

    /// `Some(+1 / -1)` when the follower values strictly rise / fall from row to row and the table has no period (the curve is
    /// then one-to-one over the table), else `None`.
    pub fn monotone(&self) -> Option<f64> {
        if self.period.is_some() {
            return None;
        }
        let s = sgn(self.y[1] - self.y[0]);
        (s != 0.0 && self.y.windows(2).all(|w| sgn(w[1] - w[0]) == s)).then_some(s)
    }

    /// The leader value whose follower value is `f` (see the module doc). `Err` names why there is none: the table is not
    /// one-to-one, or `f` lies outside its follower values.
    pub fn invert(&self, f: f64) -> Result<f64, String> {
        let Some(s) = self.monotone() else {
            return Err(if self.period.is_some() {
                "its table repeats every period, so each follower value comes back at more than one leader value".into()
            } else {
                "its table's follower values do not rise or fall steadily, so a follower value can belong to more than one leader value".into()
            });
        };
        let n = self.x.len();
        let (lo_y, hi_y) = if s > 0.0 { (self.y[0], self.y[n - 1]) } else { (self.y[n - 1], self.y[0]) };
        if !f.is_finite() || f < lo_y || f > hi_y {
            return Err(format!("the follower value {f} is outside the table's follower values [{lo_y}, {hi_y}]"));
        }
        // a row hit exactly
        if let Some(k) = self.y.iter().position(|&y| y == f) {
            return Ok(self.x[k]);
        }
        // the bracketing segment, then bisection (the cubic is monotone on it: Fritsch-Carlson slopes)
        let k = (0..n - 1).find(|&k| (self.y[k] - f) * (self.y[k + 1] - f) < 0.0).ok_or_else(|| format!("no row brackets the follower value {f}"))?;
        let (mut a, mut b) = (self.x[k], self.x[k + 1]);
        let g = |v: f64| (self.eval(v).unwrap_or(f64::NAN) - f) * s;
        for _ in 0..200 {
            let m = 0.5 * (a + b);
            if m <= a || m >= b {
                break;
            }
            if g(m) < 0.0 {
                a = m;
            } else {
                b = m;
            }
        }
        let v = if g(a).abs() <= g(b).abs() { a } else { b };
        // the check: the curve at the result gives the asked value back
        let back = self.eval(v).unwrap_or(f64::NAN);
        // (the asked value to rounding: the follower's scale, plus the slope times the leader's last bit)
        let scale = self.y.iter().fold(1.0f64, |m, y| m.max(y.abs()));
        let xs = self.x.iter().fold(1.0f64, |m, x| m.max(x.abs()));
        let dmax = self.d.iter().fold(0.0f64, |m, d| m.max(d.abs()));
        if !((back - f).abs() <= 1e-12 * scale + 1e-13 * xs * dmax) {
            return Err(format!("no leader value gives the follower value {f} back (closest {back})"));
        }
        Ok(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_are_hit_exactly_and_the_curve_is_c1() {
        let rows = [(0.0, 0.0), (40.0, 0.0), (90.0, 7.5), (130.0, 9.0), (170.0, 7.0), (220.0, 0.0), (300.0, 0.0)];
        let t = CoupleTable::new(&rows, Some(360.0)).unwrap();
        for &(x, y) in &rows {
            assert_eq!(t.eval(x), Some(y));
            assert_eq!(t.eval(x + 720.0), Some(y));
            assert_eq!(t.eval(x - 360.0), Some(y));
        }
        // C1 at every row: one-sided difference quotients agree with the slope
        for k in 0..t.x.len() {
            let x = t.x[k];
            let e = 1e-6;
            let l = (t.eval(x).unwrap() - t.eval(x - e).unwrap()) / e;
            let r = (t.eval(x + e).unwrap() - t.eval(x).unwrap()) / e;
            assert!((l - t.d[k]).abs() < 1e-4 && (r - t.d[k]).abs() < 1e-4, "row {k}: {l} {r} {}", t.d[k]);
        }
        // no overshoot: base circle stays at 0
        for i in 0..=100 {
            let v = 220.0 + 80.0 * i as f64 / 100.0;
            assert_eq!(t.eval(v), Some(0.0));
        }
    }

    #[test]
    fn bad_tables_are_refused_with_the_reason() {
        let ok = [(0.0, 0.0), (1.0, 1.0), (2.0, 4.0), (3.0, 9.0)];
        assert!(CoupleTable::new(&ok[..3], None).unwrap_err().contains("at least 4"));
        assert!(CoupleTable::new(&[(0.0, 0.0), (1.0, f64::NAN), (2.0, 4.0), (3.0, 9.0)], None).unwrap_err().contains("finite"));
        assert!(CoupleTable::new(&[(0.0, 0.0), (1.0, 1.0), (1.0, 4.0), (3.0, 9.0)], None).unwrap_err().contains("same leader"));
        assert!(CoupleTable::new(&[(0.0, 0.0), (2.0, 1.0), (1.0, 4.0), (3.0, 9.0)], None).unwrap_err().contains("rise strictly"));
        assert!(CoupleTable::new(&ok, Some(2.0)).unwrap_err().contains("more than the period"));
        assert!(CoupleTable::new(&ok, Some(0.0)).unwrap_err().contains("positive"));
        assert!(CoupleTable::new(&ok, Some(3.0)).unwrap_err().contains("differs"));
        assert!(CoupleTable::new(&ok, None).unwrap().eval(3.5).is_none());
    }

    #[test]
    fn a_monotone_table_inverts_and_others_do_not() {
        let t = CoupleTable::new(&[(0.0, 0.0), (10.0, 1.0), (20.0, 5.0), (30.0, 6.0), (40.0, 10.0)], None).unwrap();
        for i in 0..=50 {
            let v = 40.0 * i as f64 / 50.0;
            let f = t.eval(v).unwrap();
            let back = t.invert(f).unwrap();
            assert!((back - v).abs() < 1e-9, "{v} -> {f} -> {back}");
        }
        assert!(t.invert(11.0).is_err());
        let p = CoupleTable::new(&[(0.0, 0.0), (90.0, 5.0), (180.0, 8.0), (270.0, 5.0)], Some(360.0)).unwrap();
        assert!(p.invert(4.0).unwrap_err().contains("repeats"));
        let up_down = CoupleTable::new(&[(0.0, 0.0), (10.0, 5.0), (20.0, 8.0), (30.0, 5.0)], None).unwrap();
        assert!(up_down.invert(4.0).unwrap_err().contains("steadily"));
    }
}
