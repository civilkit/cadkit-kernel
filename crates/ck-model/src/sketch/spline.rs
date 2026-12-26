//! Interpolating sketch spline (`{"type":"spline","pts":[..],"closed":?}`).
//!
//! Port of the client's `lt` class (app.pretty.js l.1237): a C2 cubic
//! spline through the points, parametrised by chord length, with natural
//! end conditions (open) or periodic conditions (closed). Moments are solved
//! with the client's dense Gauss-Jordan `fd()`.
//!
//! Parameter `s` runs over `[0, length]` (sum of chord lengths).
//!
//! Also: the control-point spline (`cvspline`) evaluation used by the sketch
//! solver - the client's `ze` (definition validation + default knots) and
//! `Se`/`ei`/`go`/`ul`/`ho`/`fl` (derivative evaluation), dimension-generic
//! so the 2D solver and the 3D solver share it.

/// Dense Gauss-Jordan with partial pivoting (client `fd()`); zero pivots
/// yield 0 for that unknown.
pub(crate) fn gauss_jordan(a: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let t = b.len();
    let mut n: Vec<Vec<f64>> = a.iter().zip(b).map(|(r, &v)| {
        let mut r = r.clone();
        r.push(v);
        r
    }).collect();
    for s in 0..t {
        let mut i = s;
        for a in s + 1..t {
            if n[a][s].abs() > n[i][s].abs() {
                i = a;
            }
        }
        n.swap(s, i);
        let o = n[s][s];
        if o.abs() < 1e-300 {
            continue;
        }
        for a in 0..t {
            if a == s {
                continue;
            }
            let l = n[a][s] / o;
            if l != 0.0 {
                for c in s..=t {
                    n[a][c] -= l * n[s][c];
                }
            }
        }
    }
    (0..t).map(|i| if n[i][i].abs() > 1e-300 { n[i][t] / n[i][i] } else { 0.0 }).collect()
}

#[derive(Debug, Clone)]
pub struct InterpSpline {
    pub p: Vec<[f64; 2]>,
    pub closed: bool,
    /// Chord lengths per span.
    pub h: Vec<f64>,
    pub knots: Vec<f64>,
    /// Second-derivative moments per coordinate, one per point: the second derivative at the START of span `u`
    /// (the right side of point `u`); for the last point of an open spline, its (left) second derivative.
    pub m: [Vec<f64>; 2],
    /// `None` (no tangent handles): the spline is C2 and the second derivative at the END of span `s` is `m[(s+1) % n]`.
    /// `Some`: one value per span, the second derivative at the end of span `s` (the left side of point `s+1`); it
    /// differs from `m[s+1]` only at a point with a tangent handle, where the curve is C1 but not C2.
    pub m_end: Option<[Vec<f64>; 2]>,
    /// Tangent handle per kept point (`d` = first derivative with respect to the chord-length parameter), empty when
    /// the spline has none.
    pub tangents: Vec<Option<[f64; 2]>>,
}

/// One `tangents` entry of a sketch spline: `{"p": "<fit point id>", "d": [dx, dy]}`. `d` is `None` when the entry
/// is malformed (missing or non-numeric `d`, `p` not a string); building the spline refuses it with a reason.
#[derive(Debug, Clone, PartialEq)]
pub struct SplineTangent {
    pub p: String,
    pub d: Option<[f64; 2]>,
}

/// The interpolating spline of a sketch `spline` entity: `pos` resolves a point id (unresolved ids are skipped, as
/// the profile always did). No `tangents`: exactly [`InterpSpline::new`]. `Err`: the reason the tangent entries
/// or the curve built from them are refused.
pub fn sketch_spline(
    pts: &[String],
    closed: bool,
    tangents: &[SplineTangent],
    pos: impl Fn(&str) -> Option<[f64; 2]>,
) -> Result<Option<InterpSpline>, String> {
    if tangents.is_empty() {
        let ps: Vec<[f64; 2]> = pts.iter().filter_map(|p| pos(p)).collect();
        return Ok(InterpSpline::new(&ps, closed));
    }
    let slots = tangent_slots(pts, tangents)?;
    let (mut ps, mut ts) = (vec![], vec![]);
    for (p, t) in pts.iter().zip(slots) {
        if let Some(q) = pos(p) {
            ps.push(q);
            ts.push(t);
        }
    }
    InterpSpline::with_tangents(&ps, closed, &ts)
}

/// The effective first derivative (with respect to the chord-length parameter) at every entry of `pts`, in `pts`
/// order: the handle's `d` where one is set, else the curve's own derivative there. `None` when the spline does not
/// build (fewer than 2 distinct points, an unresolved point id, or refused tangents).
pub fn fit_tangents(
    pts: &[String],
    closed: bool,
    tangents: &[SplineTangent],
    pos: impl Fn(&str) -> Option<[f64; 2]>,
) -> Option<Vec<[f64; 2]>> {
    let xy: Vec<[f64; 2]> = pts.iter().map(|p| pos(p)).collect::<Option<_>>()?;
    let sp = sketch_spline(pts, closed, tangents, &pos).ok()??;
    let tk = sp.point_tangents();
    // map every input point onto its kept point (coincident neighbours and a closing repeat collapse onto one)
    let o = sp.p.len();
    let mut out = Vec::with_capacity(xy.len());
    let mut u = 0usize;
    for q in &xy {
        let near = |k: usize| (sp.p[k][0] - q[0]).hypot(sp.p[k][1] - q[1]) <= 1e-9;
        if !near(u) {
            if u + 1 < o && near(u + 1) {
                u += 1;
            } else if near(0) {
                u = 0;
            } else {
                return None;
            }
        }
        out.push(tk[u]);
    }
    Some(out)
}

/// Error code of a refused `tangents` entry (messages_table.rs).
pub const TANGENT_CODE: &str = "splineTangentBad";
/// Error code of a spline whose built curve fails the independent check of its tangents (messages_table.rs).
pub const TANGENT_CHECK_CODE: &str = "splineTangentCheck";

/// Parse a spline's `tangents` array (absent or not an array: none).
pub fn parse_tangents(j: Option<&ck_json::Json>) -> Vec<SplineTangent> {
    use ck_json::Json;
    let Some(a) = j.and_then(|v| v.as_arr()) else { return vec![] };
    a.iter()
        .map(|e| {
            let p = e.get("p").and_then(|v| v.as_str()).map(|s| s.to_string());
            let d = match e.get("d") {
                Some(Json::Arr(v)) if v.len() == 2 => match (&v[0], &v[1]) {
                    (Json::Num(x), Json::Num(y)) => Some([*x, *y]),
                    _ => None,
                },
                _ => None,
            };
            match p {
                Some(p) => SplineTangent { p, d },
                None => SplineTangent { p: String::new(), d: None },
            }
        })
        .collect()
}

/// The tangent handle of each fit point of a spline (in `pts` order), or the reason the entries are refused:
/// a malformed entry, a point id that is not one of `pts`, two entries for one point, a zero or non-finite `d`.
/// A spline that lists one point id twice (a closed loop drawn back to its start) takes the entry at every
/// occurrence.
pub fn tangent_slots(pts: &[String], tangents: &[SplineTangent]) -> Result<Vec<Option<[f64; 2]>>, String> {
    let mut slots = vec![None; pts.len()];
    let mut seen: Vec<&str> = vec![];
    for (i, t) in tangents.iter().enumerate() {
        if t.p.is_empty() {
            return Err(format!("tangents[{i}] has no fit point id \"p\""));
        }
        let Some(d) = t.d else {
            return Err(format!("tangents[{i}] (point {}) has no direction \"d\": [dx, dy] with two numbers", t.p));
        };
        if !(d[0].is_finite() && d[1].is_finite()) {
            return Err(format!("tangents[{i}] (point {}) has a non-finite direction", t.p));
        }
        if d[0].hypot(d[1]) <= 1e-12 {
            return Err(format!("tangents[{i}] (point {}) has a zero direction: give a non-zero [dx, dy]", t.p));
        }
        if seen.contains(&t.p.as_str()) {
            return Err(format!("tangents lists point {} twice: keep one entry per fit point", t.p));
        }
        seen.push(&t.p);
        let mut hit = false;
        for (k, q) in pts.iter().enumerate() {
            if *q == t.p {
                slots[k] = Some(d);
                hit = true;
            }
        }
        if !hit {
            return Err(format!("tangents[{i}] names point {}, which is not a fit point of the spline", t.p));
        }
    }
    Ok(slots)
}

impl InterpSpline {
    /// Build from points. Returns `None` for fewer than 2 distinct points
    /// (client `Xi()` drops consecutive duplicates closer than 1e-9).
    pub fn new(pts: &[[f64; 2]], closed: bool) -> Option<InterpSpline> {
        let mut n: Vec<[f64; 2]> = Vec::new();
        for (i, p) in pts.iter().enumerate() {
            if i == 0 || {
                let q = n[n.len() - 1];
                let dx = p[0] - q[0];
                let dy = p[1] - q[1];
                (dx * dx + dy * dy).sqrt() > 1e-9
            } {
                n.push(*p);
            }
        }
        if n.len() < 2 || (closed && n.len() < 3) {
            return None;
        }
        if closed && n.len() > 2 {
            let (f, l) = (n[0], n[n.len() - 1]);
            let res = {
                let dx = f[0] - l[0];
                let dy = f[1] - l[1];
                (dx * dx + dy * dy).sqrt() < 1e-12
            }; if res {
                n.pop();
            }
        }
        let closed = closed && n.len() > 2;
        let o = n.len();
        let spans = if closed { o } else { o - 1 };
        let h: Vec<f64> = (0..spans)
            .map(|l| {
                let (a, b) = (n[l], n[(l + 1) % o]);
                let dx = b[0] - a[0];
                let dy = b[1] - a[1];
                dx.hypot(dy).max(1e-12)
            })
            .collect();
        let mut knots = vec![0.0];
        for l in &h {
            knots.push(knots[knots.len() - 1] + l);
        }
        let mut m = [vec![0.0; o], vec![0.0; o]];
        for l in 0..2 {
            if o == 2 && !closed {
                m[l] = vec![0.0, 0.0];
                continue;
            }
            let c: Vec<f64> = n.iter().map(|u| u[l]).collect();
            let mut a = vec![vec![0.0; o]; o];
            let mut d = vec![0.0; o];
            for u in 0..o {
                if !closed && (u == 0 || u == o - 1) {
                    a[u][u] = 1.0;
                    continue;
                }
                let mm = (u + o - 1) % o;
                let p = (u + 1) % o;
                let (g, k) = (h[mm], h[u]);
                a[u][mm] += g;
                a[u][u] += 2.0 * (g + k);
                a[u][p] += k;
                d[u] = 6.0 * ((c[p] - c[u]) / k - (c[u] - c[mm]) / g);
            }
            m[l] = gauss_jordan(&a, &d);
        }
        Some(InterpSpline { p: n, closed, h, knots, m, m_end: None, tangents: vec![] })
    }

    /// Build with optional tangent handles, one slot per entry of `pts` (`tangents` empty or all `None`: exactly
    /// [`InterpSpline::new`]). `Ok(None)`: fewer than 2 distinct points (3 when closed), as `new`. `Err`: two
    /// coincident consecutive points carry different tangents, or the built curve fails [`InterpSpline::verify`].
    ///
    /// At a point with a handle `d` the curve passes through the point with first derivative exactly `d` (with
    /// respect to the chord-length parameter `s`, so `|d| = 1` is natural speed) on both sides; the second
    /// derivative may jump there (C1, not C2). Every other point keeps the C2 condition, and an open end without a
    /// handle keeps the natural (zero curvature) condition. Closed splines treat every point, the seam point 0
    /// included, as interior.
    pub fn with_tangents(pts: &[[f64; 2]], closed: bool, tangents: &[Option<[f64; 2]>]) -> Result<Option<InterpSpline>, String> {
        if tangents.iter().all(|t| t.is_none()) {
            return Ok(InterpSpline::new(pts, closed));
        }
        let dist = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        let merge = |slot: &mut Option<[f64; 2]>, t: Option<[f64; 2]>| -> Result<(), String> {
            match (*slot, t) {
                (_, None) => Ok(()),
                (None, Some(d)) => {
                    *slot = Some(d);
                    Ok(())
                }
                (Some(a), Some(b)) if a == b => Ok(()),
                _ => Err("two coincident fit points carry different tangents".to_string()),
            }
        };
        let mut n: Vec<[f64; 2]> = Vec::new();
        let mut tn: Vec<Option<[f64; 2]>> = Vec::new();
        for (i, p) in pts.iter().enumerate() {
            let t = tangents.get(i).copied().flatten();
            if i == 0 || dist(*p, n[n.len() - 1]) > 1e-9 {
                n.push(*p);
                tn.push(t);
            } else {
                let k = tn.len() - 1;
                merge(&mut tn[k], t)?;
            }
        }
        if n.len() < 2 || (closed && n.len() < 3) {
            return Ok(None);
        }
        if closed && n.len() > 2 && dist(n[0], n[n.len() - 1]) < 1e-12 {
            n.pop();
            let t = tn.pop().flatten();
            merge(&mut tn[0], t)?;
        }
        let closed = closed && n.len() > 2;
        let o = n.len();
        let spans = if closed { o } else { o - 1 };
        let h: Vec<f64> = (0..spans).map(|l| dist(n[(l + 1) % o], n[l]).max(1e-12)).collect();
        let mut knots = vec![0.0];
        for l in &h {
            knots.push(knots[knots.len() - 1] + l);
        }
        // unknowns: one second derivative per point, two (left / right of the point) at a point with a handle that
        // has a span on both sides
        let (mut li, mut ri) = (vec![0usize; o], vec![0usize; o]);
        let mut nv = 0;
        for u in 0..o {
            let two = tn[u].is_some() && (closed || (u != 0 && u != o - 1));
            li[u] = nv;
            ri[u] = if two { nv + 1 } else { nv };
            nv += if two { 2 } else { 1 };
        }
        let mut m = [vec![0.0; o], vec![0.0; o]];
        let mut m_end = [vec![0.0; spans], vec![0.0; spans]];
        for l in 0..2 {
            let c: Vec<f64> = n.iter().map(|q| q[l]).collect();
            let mut a = vec![vec![0.0; nv]; nv];
            let mut d = vec![0.0; nv];
            for u in 0..o {
                let has_left = closed || u > 0;
                let has_right = closed || u + 1 < o;
                let mm = (u + o - 1) % o;
                let pp = (u + 1) % o;
                match tn[u] {
                    None if !(has_left && has_right) => {
                        // natural open end
                        a[li[u]][li[u]] = 1.0;
                    }
                    None => {
                        // C2: the first derivatives from both sides agree (one shared second derivative)
                        let (g, k) = (h[mm], h[u]);
                        a[li[u]][ri[mm]] += g;
                        a[li[u]][li[u]] += 2.0 * (g + k);
                        a[li[u]][li[pp]] += k;
                        d[li[u]] = 6.0 * ((c[pp] - c[u]) / k - (c[u] - c[mm]) / g);
                    }
                    Some(t) => {
                        // S'(u-) = t: (c_u - c_mm)/g + g (M_mm+ + 2 M_u-)/6 = t
                        if has_left {
                            let g = h[mm];
                            a[li[u]][ri[mm]] += g;
                            a[li[u]][li[u]] += 2.0 * g;
                            d[li[u]] = 6.0 * (t[l] - (c[u] - c[mm]) / g);
                        }
                        // S'(u+) = t: (c_pp - c_u)/k - k (2 M_u+ + M_pp-)/6 = t
                        if has_right {
                            let k = h[u];
                            a[ri[u]][ri[u]] += 2.0 * k;
                            a[ri[u]][li[pp]] += k;
                            d[ri[u]] = 6.0 * ((c[pp] - c[u]) / k - t[l]);
                        }
                    }
                }
            }
            let x = gauss_jordan(&a, &d);
            for u in 0..o {
                m[l][u] = if closed || u + 1 < o { x[ri[u]] } else { x[li[u]] };
            }
            for s in 0..spans {
                m_end[l][s] = x[li[(s + 1) % o]];
            }
        }
        let sp = InterpSpline { p: n, closed, h, knots, m, m_end: Some(m_end), tangents: tn };
        sp.verify(pts)?;
        Ok(Some(sp))
    }

    /// Independent check of a spline with tangent handles: the curve passes through every input point (within
    /// 1e-9 of the point scale), and at every point with a handle `d` the one-sided finite-difference derivatives
    /// of the evaluated curve (second-order differences, step 1e-3 of the neighbouring span) both match `d`
    /// within `1e-5 * (1 + |d|)`. Uses only [`InterpSpline::eval`], not the moments.
    pub fn verify(&self, pts: &[[f64; 2]]) -> Result<(), String> {
        let scale = pts.iter().fold(1.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs()));
        let o = self.p.len();
        for q in pts {
            let hit = (0..o).any(|u| {
                let e = self.eval(self.knots[u]);
                (e[0] - q[0]).hypot(e[1] - q[1]) <= 1e-9 * scale
            });
            if !hit {
                return Err(format!("the curve misses the fit point ({}, {})", q[0], q[1]));
            }
        }
        for u in 0..o {
            let Some(d) = self.tangents.get(u).copied().flatten() else { continue };
            let s0 = self.knots[u];
            let tol = 1e-5 * (1.0 + d[0].hypot(d[1]));
            let mut sides = vec![];
            if self.closed || u + 1 < o {
                sides.push((1.0, self.h[u]));
            }
            if self.closed || u > 0 {
                sides.push((-1.0, self.h[(u + o - 1) % o]));
            }
            for (sg, span) in sides {
                let e = 1e-3 * span;
                // at an open end the left side of point 0 / right side of the last point do not exist
                let at = |k: f64| {
                    let s = s0 + sg * k * e;
                    let s = if self.closed && s < 0.0 { s + self.length() } else { s };
                    self.eval(s)
                };
                let (f0, f1, f2) = (at(0.0), at(1.0), at(2.0));
                let fd = [
                    sg * (-3.0 * f0[0] + 4.0 * f1[0] - f2[0]) / (2.0 * e),
                    sg * (-3.0 * f0[1] + 4.0 * f1[1] - f2[1]) / (2.0 * e),
                ];
                if !((fd[0] - d[0]).hypot(fd[1] - d[1]) <= tol) {
                    return Err(format!(
                        "at fit point {u} the curve leaves in direction ({:.6}, {:.6}) instead of the tangent ({}, {})",
                        fd[0], fd[1], d[0], d[1]
                    ));
                }
            }
        }
        Ok(())
    }

    /// The first derivative at each kept point (a handle's `d` exactly where one is set, else the curve's own).
    pub fn point_tangents(&self) -> Vec<[f64; 2]> {
        (0..self.p.len()).map(|u| self.tangents.get(u).copied().flatten().unwrap_or_else(|| self.at(self.knots[u], 1))).collect()
    }

    pub fn length(&self) -> f64 {
        self.knots[self.knots.len() - 1]
    }

    fn locate(&self, e: f64) -> (usize, f64) {
        let t = self.length();
        let e = if self.closed { ((e % t) + t) % t } else { e.max(0.0).min(t) };
        let (mut n, mut s) = (0usize, self.h.len());
        while s - n > 1 {
            let i = (n + s) >> 1;
            if self.knots[i] <= e {
                n = i;
            } else {
                s = i;
            }
        }
        (n, e - self.knots[n])
    }

    /// Point (`deriv == 0`) or derivative (`1`, `2`) at arc-length-ish
    /// parameter `e` (client `at()`).
    pub fn at(&self, e: f64, deriv: u32) -> [f64; 2] {
        let n = self.length();
        if !self.closed && (e < 0.0 || e > n) {
            let b = if e < 0.0 { 0.0 } else { n };
            let w = self.at(b, 0);
            let y = self.at(b, 1);
            return match deriv {
                0 => [w[0] + y[0] * (e - b), w[1] + y[1] * (e - b)],
                1 => y,
                _ => [0.0, 0.0],
            };
        }
        let (s, i) = self.locate(e);
        let o = (s + 1) % self.p.len();
        let a = self.h[s];
        let l = a - i;
        let mut out = [0.0; 2];
        for k in 0..2 {
            let (c, hh) = (self.m[k][s], self.m_end.as_ref().map_or(self.m[k][o], |me| me[k][s]));
            let (d, u) = (self.p[s][k], self.p[o][k]);
            out[k] = match deriv {
                0 => (c * l * l * l + hh * i * i * i) / (6.0 * a) + (d / a - (c * a) / 6.0) * l + (u / a - (hh * a) / 6.0) * i,
                1 => (-c * l * l + hh * i * i) / (2.0 * a) - (d / a - (c * a) / 6.0) + (u / a - (hh * a) / 6.0),
                3 => (hh - c) / a,
                _ => (c * l + hh * i) / a,
            };
        }
        out
    }

    pub fn eval(&self, e: f64) -> [f64; 2] {
        self.at(e, 0)
    }

    /// Closest parameter to `q` (client `lt.param` without the optional
    /// Newton hint): sample `max(16, spans*12)` params, then Newton.
    pub fn param(&self, q: &[f64; 2]) -> f64 {
        let n = self.length();
        let o = 16usize.max(self.h.len() * 12);
        let mut s = 0.0f64;
        let mut best = f64::INFINITY;
        for l in 0..=o {
            let c = n * l as f64 / o as f64;
            let p = self.eval(c);
            let d = (p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1]);
            if d < best {
                best = d;
                s = c;
            }
        }
        self.newton_param(q, s)
    }

    /// Client `lt.newtonParam`: 30 steps, step clamped to `0.25 * max(h)`,
    /// NO clamping of the parameter itself (the eval clamps).
    fn newton_param(&self, q: &[f64; 2], t: f64) -> f64 {
        let n = self.length();
        let mut s = t;
        let m = 0.25 * self.h.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        for _ in 0..30 {
            let o = self.eval(s);
            let a = self.at(s, 1);
            let l = self.at(s, 2);
            let c = [o[0] - q[0], o[1] - q[1]];
            let h = c[0] * a[0] + c[1] * a[1];
            let d = a[0] * a[0] + a[1] * a[1] + c[0] * l[0] + c[1] * l[1];
            if !(d.abs() > 1e-300) {
                break;
            }
            let mut u = h / d;
            if u.abs() > m {
                u = u.signum() * m;
            }
            s -= u;
            if u.abs() < 1e-13 * (1.0 + n) {
                break;
            }
        }
        s
    }
}

// ---------------------------------------------------------------------------
// Control-point splines: the client's `ze` / `Se` (app.pretty.js l.677/l.820).
// Generic over the point dimension (2 for the sketch solver, 3 for sketch3,
// 4 for the homogeneous curves behind `ref` entities).

/// Default knot vector (client `fo`): clamped `[0]*p ++ [0..=n-p] ++ [n-p]*p`,
/// periodic uniform `[0..=n]`.
pub fn default_knots(n: usize, p: usize, closed: bool) -> Vec<f64> {
    if closed {
        return (0..=n).map(|i| i as f64).collect();
    }
    let inner = n - p;
    let mut k = vec![0.0; p];
    for i in 0..=inner {
        k.push(i as f64);
    }
    k.extend(std::iter::repeat_n(inner as f64, p));
    k
}

/// Default degree (client `Jt`).
pub fn default_degree(n: usize, closed: bool) -> f64 {
    if closed {
        1.0f64.max(3.0f64.min(n as f64 - 1.0))
    } else if n <= 8 {
        1.0f64.max(n as f64 - 1.0)
    } else {
        5.0
    }
}

/// Validated spline definition (client `ze` return).
#[derive(Debug, Clone)]
pub struct BsDef {
    pub p: usize,
    pub knots: Vec<f64>,
    pub closed: bool,
}

/// Validate + build (client `ze`). `degree`/`knots` as given (`None` = the
/// client's `null` defaults).
pub fn bs_def(n_pts: usize, degree: Option<f64>, knots: Option<&[f64]>, closed: bool) -> Option<BsDef> {
    let d = degree.map(|d| (d + 0.5).floor()).unwrap_or_else(|| default_degree(n_pts, closed));
    if !(1.0..=9.0).contains(&d) || d.fract() != 0.0 {
        return None;
    }
    let p = d as usize;
    if closed {
        if n_pts < 3.max(p + 1) {
            return None;
        }
    } else if n_pts < p + 1 {
        return None;
    }
    let k = match knots {
        Some(t) if !t.is_empty() => t.to_vec(),
        _ => default_knots(n_pts, p, closed),
    };
    if k.iter().any(|l| !l.is_finite()) {
        return None;
    }
    for w in k.windows(2) {
        if w[1] < w[0] {
            return None;
        }
    }
    let repeated = |l: &[f64]| {
        (0..l.len()).any(|h| h + p < l.len() && l[h + p] == l[h])
    };
    if closed {
        if k.len() != n_pts + 1 || !(k[n_pts] > k[0]) || repeated(&k[..n_pts]) {
            return None;
        }
    } else {
        if k.len() != n_pts + p + 1 {
            return None;
        }
        for l in 1..=p {
            if k[l] != k[0] || k[k.len() - 1 - l] != k[k.len() - 1] {
                return None;
            }
        }
        if !(k[n_pts] > k[p]) || repeated(&k[p + 1..n_pts]) {
            return None;
        }
    }
    Some(BsDef { p, knots: k, closed })
}

/// Evaluable spline (client `Se` = `ei(def)`).
#[derive(Debug, Clone)]
pub struct Bspline<const D: usize> {
    pub p: usize,
    /// Remapped knots (client `ei` `U`).
    pub u: Vec<f64>,
    /// Control points (periodic-wrapped for closed; client `ei` `C`).
    pub c: Vec<[f64; D]>,
    pub a: f64,
    pub b: f64,
    pub closed: bool,
    /// Distinct knot values in `[a, b]` (client `ld`).
    pub knots_list: Vec<f64>,
}

impl<const D: usize> Bspline<D> {
    pub fn new(def: &BsDef, pts: &[[f64; D]]) -> Bspline<D> {
        let s = pts.len();
        let p = def.p;
        let (u, c) = if def.closed {
            let h = def.knots[s] - def.knots[0];
            let mut u = Vec::with_capacity(s + 2 * p + 1);
            for d in 0..=(s + 2 * p) {
                let v = d as isize - p as isize;
                let m = v.div_euclid(s as isize);
                let r = v - m * s as isize;
                u.push(def.knots[r as usize] + m as f64 * h - def.knots[0]);
            }
            let mut c = Vec::with_capacity(s + p);
            for d in 0..s + p {
                c.push(pts[d % s]);
            }
            (u, c)
        } else {
            let k0 = def.knots[p];
            (def.knots.iter().map(|h| h - k0).collect(), pts.to_vec())
        };
        let a = u[p];
        let b = u[c.len()];
        let mut knots_list = Vec::new();
        for t in p..=c.len() {
            let n = u[t];
            if knots_list.is_empty() || n > knots_list[knots_list.len() - 1] + 1e-12 * (b - a) {
                knots_list.push(n);
            }
        }
        Bspline { p, u, c, a, b, closed: def.closed, knots_list }
    }

    /// Build from raw curve data (client `an`).
    pub fn from_curve(
        pts: &[[f64; D]],
        degree: Option<f64>,
        knots: Option<&[f64]>,
        closed: bool,
    ) -> Option<Bspline<D>> {
        let def = bs_def(pts.len(), degree, knots, closed)?;
        Some(Bspline::new(&def, pts))
    }

    pub fn length(&self) -> f64 {
        self.b
    }

    /// Clamp into the domain (client `fl`).
    fn fl(&self, e: f64) -> f64 {
        if !self.closed {
            return self.a.max(self.b.min(e));
        }
        let t = self.b - self.a;
        let mut n = self.a + (((e - self.a) % t) + t) % t;
        if n >= self.b {
            n = self.a;
        }
        n
    }

    /// Knot span (client `go` - FindSpan with the walks past repeated knots).
    pub fn go(&self, n: f64) -> usize {
        let t = self.c.len();
        let (e, r) = (self.p, &self.u);
        if n >= r[t] {
            let mut o = t - 1;
            while o > e && r[o] >= r[t] {
                o -= 1;
            }
            return o;
        }
        if n <= r[e] {
            let mut o = e;
            while o + 1 < t && r[o + 1] <= r[e] {
                o += 1;
            }
            return o;
        }
        let (mut s, mut i) = (e, t);
        while i - s > 1 {
            let o = (s + i) >> 1;
            if r[o] <= n {
                s = o;
            } else {
                i = o;
            }
        }
        s
    }

    /// Basis derivatives up to `nd` (client `ul`, Piegl & Tiller A2.3).
    pub fn ul(&self, span: usize, n: f64, nd: usize) -> Vec<Vec<f64>> {
        let p = self.p;
        let r = &self.u;
        let mut ndu = vec![vec![0.0; p + 1]; p + 1];
        let mut left = vec![0.0; p + 1];
        let mut right = vec![0.0; p + 1];
        ndu[0][0] = 1.0;
        for d in 1..=p {
            left[d] = n - r[span + 1 - d];
            right[d] = r[span + d] - n;
            let mut saved = 0.0;
            for m in 0..d {
                ndu[d][m] = right[m + 1] + left[d - m];
                let temp = if ndu[d][m] != 0.0 { ndu[m][d - 1] / ndu[d][m] } else { 0.0 };
                ndu[m][d] = saved + right[m + 1] * temp;
                saved = left[d - m] * temp;
            }
            ndu[d][d] = saved;
        }
        let mut l = vec![vec![0.0; p + 1]; nd + 1];
        for d in 0..=p {
            l[0][d] = ndu[d][p];
        }
        let mut c = vec![vec![0.0; p + 1]; 2];
        for d in 0..=p {
            let (mut uu, mut m) = (0usize, 1usize);
            c[0][0] = 1.0;
            for pp in 1..=nd.min(p) {
                let mut g = 0.0;
                let k = d as isize - pp as isize;
                let b = p - pp;
                if d >= pp {
                    let kk = k as usize;
                    c[m][0] = if ndu[b + 1][kk] != 0.0 { c[uu][0] / ndu[b + 1][kk] } else { 0.0 };
                    g = c[m][0] * ndu[kk][b];
                }
                let w: usize = if k >= -1 { 1 } else { (-k) as usize };
                let y: usize = if (d as isize - 1) <= b as isize { pp - 1 } else { p - d };
                for s in w..=y {
                    let ks = (k + s as isize) as usize;
                    c[m][s] =
                        if ndu[b + 1][ks] != 0.0 { (c[uu][s] - c[uu][s - 1]) / ndu[b + 1][ks] } else { 0.0 };
                    g += c[m][s] * ndu[ks][b];
                }
                if d <= b {
                    c[m][pp] = if ndu[b + 1][d] != 0.0 { -c[uu][pp - 1] / ndu[b + 1][d] } else { 0.0 };
                    g += c[m][pp] * ndu[d][b];
                }
                l[pp][d] = g;
                std::mem::swap(&mut uu, &mut m);
            }
        }
        let mut h = p as f64;
        for d in 1..=nd.min(p) {
            for uu in 0..=p {
                l[d][uu] *= h;
            }
            h *= (p - d) as f64;
        }
        l
    }

    /// Derivatives `[C(t), C'(t), ..]` (client `ho`).
    pub fn derivs(&self, e: f64, nd: usize) -> Vec<[f64; D]> {
        let t = self.fl(e);
        let s = self.go(t);
        let ders = self.ul(s, t, nd);
        let mut out = vec![[0.0; D]; nd + 1];
        for a in 0..=nd {
            if a > self.p {
                continue;
            }
            for cc in 0..=self.p {
                let d = ders[a][cc];
                for k in 0..D {
                    out[a][k] += self.c[s - self.p + cc][k] * d;
                }
            }
        }
        out
    }

    pub fn at(&self, e: f64, k: usize) -> [f64; D] {
        self.derivs(e, k)[k]
    }

    /// Closest parameter (client `Se.param` without the Newton hint:
    /// `max(16, spans*12*max(1, ceil(degree/3)))` samples + Newton).
    pub fn param(&self, q: &[f64; D]) -> f64 {
        let n = self.b;
        let spans = self.knots_list.len().max(1) - 1;
        let o = 16usize
            .max(spans * 12 * 1usize.max((self.p as f64 / 3.0).ceil() as usize));
        let mut s = 0.0f64;
        let mut best = f64::INFINITY;
        for l in 0..=o {
            let c = n * l as f64 / o as f64;
            let p = self.at(c, 0);
            let d: f64 = (0..D).map(|k| p[k] - q[k]).map(|d| d * d).sum();
            if d < best {
                best = d;
                s = c;
            }
        }
        self.newton_param(q, s)
    }

    /// Client `Se.newtonParam`: 40 steps, step clamped to `0.25 * max knot
    /// interval`, parameter clamped to `[0, length]` when open.
    fn newton_param(&self, q: &[f64; D], t: f64) -> f64 {
        let n = self.b;
        let step =
            0.25 * self.knots_list.windows(2).map(|w| w[1] - w[0]).fold(f64::NEG_INFINITY, f64::max);
        let mut i = t;
        for _ in 0..40 {
            let d = self.derivs(i, 2);
            let h: Vec<f64> = (0..D).map(|k| d[0][k] - q[k]).collect();
            let dd: f64 = (0..D).map(|k| h[k] * d[1][k]).sum();
            let den: f64 = (0..D).map(|k| d[1][k] * d[1][k] + h[k] * d[2][k]).sum();
            if !(den.abs() > 1e-300) {
                break;
            }
            let mut m = dd / den;
            if m.abs() > step {
                m = m.signum() * step;
            }
            i -= m;
            if !self.closed {
                i = 0.0f64.max(n.min(i));
            }
            if m.abs() < 1e-13 * (1.0 + n) {
                break;
            }
        }
        i
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolates_points() {
        let pts = [[0.0, 0.0], [10.0, 5.0], [20.0, 0.0], [30.0, 4.0]];
        let s = InterpSpline::new(&pts, false).unwrap();
        for (k, p) in pts.iter().enumerate() {
            let q = s.eval(s.knots[k]);
            assert!((q[0] - p[0]).abs() < 1e-9 && (q[1] - p[1]).abs() < 1e-9);
        }
        // natural ends: zero curvature
        let d2 = s.at(0.0, 2);
        assert!(d2[0].abs() < 1e-12 && d2[1].abs() < 1e-12);
    }

    #[test]
    fn closed_is_periodic() {
        let pts = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let s = InterpSpline::new(&pts, true).unwrap();
        assert_eq!(s.h.len(), 4);
        let a = s.at(0.0, 1);
        let b = s.at(s.length(), 1);
        assert!((a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9);
    }
}
