//! Springs with stops, torsion bars, the resting position under them and the loads, and velocities.

use crate::{add, cross, dot, norm, scale, sub, unit, Anchor, Error, Joint, Mechanism, Metric, Velocity, Wrench, V3};

/// A stop: extra stiffness once the spring has moved `gap` from its assembled length.
#[derive(Clone, Copy, Debug)]
pub struct Stop {
    pub gap: f64,
    pub rate: f64,
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum Element {
    Strut { a: Anchor, b: Anchor, start: f64, rate: f64, preload: f64, bump: Option<Stop>, droop: Option<Stop> },
    /// Torsion spring between two bodies about `axis` (in the axes of `b`); `rate` per radian.
    Torsion { a: Option<usize>, b: Option<usize>, axis: V3, rate: f64, preload: f64 },
    /// A point pushed along the world direction `normal` with `rate` times how far it is below `level` (measured
    /// along `normal`), pulling above it: a tyre on a road while the resting position is found.
    Support { at: Anchor, normal: V3, level: f64, rate: f64 },
}

/// Most corrections of one search for the resting position.
const SETTLE_STEPS: usize = 100;

impl Mechanism {
    /// A spring between two points, linear about its assembled length: it pushes with `preload` there and `rate`
    /// more per unit of compression, plus the stops. Returns its number among the springs and torsion bars.
    #[allow(clippy::too_many_arguments)]
    pub fn strut(&mut self, a: Option<usize>, pa: V3, b: Option<usize>, pb: V3, rate: f64, preload: f64, bump: Option<Stop>, droop: Option<Stop>) -> usize {
        let e = Element::Strut { a: self.anchor(a, pa), b: self.anchor(b, pb), start: norm(sub(pa, pb)), rate, preload, bump, droop };
        self.elements.push(e);
        self.elements.len() - 1
    }

    /// A torsion bar turning body `a` against body `b` about `axis`, unloaded at the assembled position but for
    /// `preload`; `rate` is per radian. Hinges must hold both bodies to that axis.
    pub fn torsion(&mut self, a: Option<usize>, b: Option<usize>, axis: V3, rate: f64, preload: f64) -> usize {
        let n = unit(axis);
        let axis = match b.and_then(|i| self.bodies.get(i)) {
            Some(p) => p.unrotate(n),
            None => n,
        };
        self.elements.push(Element::Torsion { a, b, axis, rate, preload });
        self.elements.len() - 1
    }

    /// A support (see `Element::Support`) at the point `at` of `body`.
    pub(crate) fn support(&mut self, body: usize, at: V3, normal: V3, level: f64, rate: f64) -> usize {
        let e = Element::Support { at: self.anchor(Some(body), at), normal: unit(normal), level, rate };
        self.elements.push(e);
        self.elements.len() - 1
    }

    /// Length of a spring.
    pub fn length(&self, element: usize) -> f64 {
        match self.elements.get(element) {
            Some(&Element::Strut { a, b, .. }) => norm(sub(self.point(a), self.point(b))),
            _ => 0.0,
        }
    }

    /// Angle in radians that a torsion bar is wound (body `a` against body `b`).
    pub fn twist(&self, element: usize) -> f64 {
        let Some(&Element::Torsion { a, b, axis, .. }) = self.elements.get(element) else { return 0.0 };
        let q = |i: Option<usize>| i.and_then(|i| self.bodies.get(i)).map_or([1.0, 0.0, 0.0, 0.0], |p| p.rot);
        let ([aw, ax, ay, az], [bw, bx, by, bz]) = (q(a), q(b));
        // conj(b) * a
        let (va, vb) = ([ax, ay, az], [bx, by, bz]);
        let w = bw * aw + dot(vb, va);
        let v = sub(sub(scale(va, bw), scale(vb, aw)), cross(vb, va));
        let along = dot(v, axis);
        let sign = if w < 0.0 { -1.0 } else { 1.0 };
        2.0 * (sign * along).atan2(sign * w)
    }

    /// The direction (world) along which turning body `a` against `b` winds a torsion bar up, as the rate of its twist
    /// per angle turned: the bar's axis while the bodies only turn about it, tilted where they also turn about other
    /// axes, so that the bar's couple is exactly the fall of its stored energy.
    fn winding(&self, a: Option<usize>, b: Option<usize>, axis: V3) -> V3 {
        let q = |i: Option<usize>| i.and_then(|i| self.bodies.get(i)).map_or([1.0, 0.0, 0.0, 0.0], |p| p.rot);
        let ([aw, ax, ay, az], [bw, bx, by, bz]) = (q(a), q(b));
        let (va, vb) = ([ax, ay, az], [bx, by, bz]);
        // conj(b) * a, the turn of a against b in b's axes
        let w = bw * aw + dot(vb, va);
        let v = sub(sub(scale(va, bw), scale(vb, aw)), cross(vb, va));
        let along = dot(v, axis);
        let size = w * w + along * along;
        let local = if size > 1e-12 { scale(add(add(scale(axis, w * w), scale(cross(v, axis), w)), scale(v, along)), 1.0 / size) } else { axis };
        self.direction(b, local)
    }

    /// What a spring pushes with (compression positive), or a torsion bar's torque against its twist.
    pub fn element_force(&self, element: usize) -> f64 {
        match self.elements.get(element) {
            Some(&Element::Strut { start, rate, preload, bump, droop, .. }) => {
                let c = start - self.length(element);
                let over = |s: Option<Stop>, c: f64| s.map_or(0.0, |s| s.rate * (c - s.gap).max(0.0));
                preload + rate * c + over(bump, c) - over(droop, -c)
            }
            Some(&Element::Torsion { rate, preload, .. }) => preload + rate * self.twist(element),
            Some(&Element::Support { at, normal, level, rate }) => rate * (level - dot(normal, self.point(at))),
            None => 0.0,
        }
    }

    /// Energy stored in one spring or torsion bar.
    pub(crate) fn energy(&self, element: usize) -> f64 {
        match self.elements.get(element) {
            Some(&Element::Strut { start, rate, preload, bump, droop, .. }) => {
                let c = start - self.length(element);
                let over = |s: Option<Stop>, c: f64| s.map_or(0.0, |s| 0.5 * s.rate * (c - s.gap).max(0.0).powi(2));
                preload * c + 0.5 * rate * c * c + over(bump, c) + over(droop, -c)
            }
            Some(&Element::Torsion { rate, preload, .. }) => {
                let t = self.twist(element);
                preload * t + 0.5 * rate * t * t
            }
            Some(&Element::Support { at, normal, level, rate }) => 0.5 * rate * (level - dot(normal, self.point(at))).powi(2),
            None => 0.0,
        }
    }

    /// What the springs and torsion bars put on the bodies; `joint` holds the element's number.
    pub fn element_wrenches(&self) -> Vec<Wrench> {
        let mut out = Vec::new();
        for (n, e) in self.elements.iter().enumerate() {
            let f = self.element_force(n);
            match *e {
                Element::Strut { a, b, .. } => {
                    let force = scale(unit(sub(self.point(a), self.point(b))), f);
                    for (end, sign) in [(a, 1.0), (b, -1.0)] {
                        if let Some(body) = end.body {
                            out.push(Wrench { joint: n, body, at: self.point(end), force: scale(force, sign), moment: [0.0; 3] });
                        }
                    }
                }
                Element::Torsion { a, b, axis, .. } => {
                    let moment = scale(self.winding(a, b, axis), -f);
                    for (end, sign) in [(a, 1.0), (b, -1.0)] {
                        if let Some((body, p)) = end.and_then(|i| Some((i, self.bodies.get(i)?))) {
                            out.push(Wrench { joint: n, body, at: p.pos, force: [0.0; 3], moment: scale(moment, sign) });
                        }
                    }
                }
                Element::Support { at, normal, .. } => {
                    if let Some(body) = at.body {
                        out.push(Wrench { joint: n, body, at: self.point(at), force: scale(normal, f), moment: [0.0; 3] });
                    }
                }
            }
        }
        out
    }

    /// Loads, springs and torsion bars in the solving coordinates, and the largest force (or moment at one lever arm)
    /// any one of them puts on a body: what "nothing left over" is measured against.
    pub(crate) fn applied(&self, m: &Metric, loads: &[(Anchor, V3)]) -> (Vec<f64>, f64) {
        let mut q = vec![0.0; self.bodies.len() * 6];
        let mut size = 0.0_f64;
        let mut put = |i: usize, f: V3, t: V3| {
            if let Some(q) = q.get_mut(i * 6..i * 6 + 6) {
                for k in 0..3 {
                    q[k] += f[k];
                    q[k + 3] += t[k];
                }
                size = f.into_iter().chain(t).fold(size, |w, v| w.max(v.abs()));
            }
        };
        for &(a, f) in loads {
            if let Some((i, arm)) = a.body.and_then(|i| Some((i, self.arm(m, i, a.local)?))) {
                put(i, f, scale(cross(arm, f), 1.0 / m.length));
            }
        }
        for w in self.element_wrenches() {
            if let (Some(p), Some(about)) = (self.bodies.get(w.body), m.about.get(w.body)) {
                let arm = sub(w.at, add(p.pos, p.rotate(*about)));
                put(w.body, w.force, scale(add(w.moment, cross(arm, w.force)), 1.0 / m.length));
            }
        }
        // where loads and springs all pass through nothing, rounding is still measured against something: what a
        // spring gives over a ten thousandth of a lever arm
        for e in &self.elements {
            let soft = match *e {
                Element::Strut { rate, .. } => rate * m.length,
                Element::Torsion { rate, .. } => rate / m.length,
                Element::Support { rate, .. } => rate * m.length,
            };
            size = size.max(1e-4 * soft);
        }
        (q, size)
    }

    fn potential(&self, loads: &[(Anchor, V3)]) -> f64 {
        let springs: f64 = (0..self.elements.len()).map(|i| self.energy(i)).sum();
        springs - loads.iter().filter(|(a, _)| a.body.is_some()).map(|&(a, f)| dot(f, self.point(a))).sum::<f64>()
    }

    /// Applied forces plus those of joint forces `lambda`, one entry per coordinate.
    fn out_of_balance(&self, m: &Metric, loads: &[(Anchor, V3)], lambda: &[f64]) -> Vec<f64> {
        let (mut g, _) = self.applied(m, loads);
        let (rows, _) = self.rows(m);
        for (r, &l) in rows.iter().zip(lambda) {
            for (i, d) in &r.grad {
                for k in 0..6 {
                    g[i * 6 + k] += d[k] * l;
                }
            }
        }
        g
    }

    /// The stiffness along the `free` directions: how the out-of-balance force falls off, joint forces held.
    fn stiffness(&self, m: &Metric, loads: &[(Anchor, V3)], free: &[Vec<f64>], lambda: &[f64]) -> Result<Vec<f64>, Error> {
        let n = free.len();
        let size = self.bodies.len() * 6;
        self.spend((2 * n * (100 * (lambda.len() + self.elements.len()) + size) + n * n * size) as f64)?;
        let h = 1e-6 * m.length;
        let turned: Vec<Vec<f64>> = free
            .iter()
            .map(|z| {
                let mut plus = self.clone();
                plus.move_by(m, z, h);
                let mut minus = self.clone();
                minus.move_by(m, z, -h);
                let (a, b) = (plus.out_of_balance(m, loads, lambda), minus.out_of_balance(m, loads, lambda));
                a.iter().zip(&b).map(|(a, b)| (b - a) / (2.0 * h)).collect()
            })
            .collect();
        let mut k = vec![0.0; n * n];
        for i in 0..n {
            for j in 0..n {
                k[i * n + j] = dot_all(&free[i], &turned[j]);
            }
        }
        for i in 0..n {
            for j in 0..i {
                let mean = 0.5 * (k[i * n + j] + k[j * n + i]);
                k[i * n + j] = mean;
                k[j * n + i] = mean;
            }
        }
        Ok(k)
    }

    /// Moves the free coordinates to where springs, torsion bars and loads are at rest (the least stored energy
    /// nearby, so a stable position), keeping every joint and drive met. Directions that nothing pushes on stay
    /// where they are. Without springs nothing is done. Poses are left as they were when it fails.
    pub fn settle(&mut self, loads: &[(Anchor, V3)]) -> Result<(), Error> {
        if self.elements.is_empty() || self.bodies.is_empty() {
            return Ok(());
        }
        let before = (self.bodies.clone(), self.joints.clone());
        let result = self.search(loads);
        if result.is_err() {
            (self.bodies, self.joints) = before;
        }
        result
    }

    fn search(&mut self, loads: &[(Anchor, V3)]) -> Result<(), Error> {
        let mut damping = 1e-6;
        let (mut worst, mut size) = (f64::INFINITY, 0.0);
        for _ in 0..SETTLE_STEPS {
            let m = self.metric();
            let (rows, _) = self.rows(&m);
            let factor = self.factor(&rows)?;
            let free = factor.free();
            let q;
            (q, size) = self.applied(&m, loads);
            let pull: Vec<f64> = free.iter().map(|z| dot_all(z, &q)).collect();
            worst = pull.iter().fold(0.0, |w: f64, v| if v.is_finite() { w.max(v.abs()) } else { f64::INFINITY });
            if worst <= 1e-10 * size {
                return Ok(());
            }
            if !worst.is_finite() {
                break;
            }
            // the joint forces that leave only the free part of the load over
            let lambda = factor.forces(&q);
            let k = self.stiffness(&m, loads, &free, &lambda)?;
            let n = free.len();
            let stiffest = (0..n).fold(size / m.length, |w: f64, i| w.max(k[i * n + i].abs()));
            let energy = self.potential(loads);
            let mut moved = false;
            while damping < 1e12 {
                self.spend((n * n * n / 3) as f64)?;
                let mut a = k.clone();
                (0..n).for_each(|i| a[i * n + i] += damping * stiffest);
                damping *= 10.0;
                let Some(step) = cholesky_solve(a, &pull) else { continue };
                // no single correction turns a body more than 0.1 rad, or moves it more than a tenth of the mechanism's
                // size (the far end of a chain moves by many lever arms)
                let mut d = vec![0.0; self.bodies.len() * 6];
                for (z, s) in free.iter().zip(&step) {
                    d.iter_mut().zip(z).for_each(|(d, z)| *d += z * s);
                }
                let far = d.iter().enumerate().fold(1.0, |w: f64, (i, v)| w.max(v.abs() / (0.1 * if i % 6 < 3 { m.span.max(m.length) } else { m.length })));
                let mut trial = self.clone();
                trial.move_by(&m, &d, 1.0 / far);
                match trial.solve_near() {
                    Err(Error::TooMuchWork) => return Err(Error::TooMuchWork),
                    Err(_) => continue,
                    Ok(()) => {}
                }
                // lower energy, or (where the change is lost in rounding) a smaller pull
                let lower = trial.potential(loads);
                let noise = 1e-10 * (energy.abs() + size * m.length);
                if lower < energy - noise || (lower <= energy + noise && trial.pull(loads)? < worst) {
                    (self.bodies, self.joints) = (trial.bodies, trial.joints);
                    moved = true;
                    damping = (damping * 0.01).max(1e-9);
                    break;
                }
            }
            if !moved {
                break;
            }
        }
        // no correction helps any more: rounding, if what is left is this small
        if worst <= 1e-7 * size {
            return Ok(());
        }
        Err(Error::NoEquilibrium { unbalanced: worst })
    }

    /// The worst applied force left along the free directions.
    fn pull(&self, loads: &[(Anchor, V3)]) -> Result<f64, Error> {
        let m = self.metric();
        let (rows, _) = self.rows(&m);
        let (q, _) = self.applied(&m, loads);
        Ok(self.factor(&rows)?.free().iter().fold(0.0, |w: f64, z| w.max(dot_all(z, &q).abs())))
    }

    /// The motions the joints leave free that the springs, bars and loads do not hold either: those along which the
    /// stored energy does not rise.
    pub fn loose_motions(&self, loads: &[(Anchor, V3)]) -> Result<Vec<Velocity>, Error> {
        let m = self.metric();
        let (rows, _) = self.rows(&m);
        let factor = self.factor(&rows)?;
        let free = factor.free();
        let n = free.len();
        if n == 0 {
            return Ok(Vec::new());
        }
        let (q, size) = self.applied(&m, loads);
        let k = self.stiffness(&m, loads, &free, &factor.forces(&q))?;
        // twelve sweeps of rotations are more than symmetric matrices need
        self.spend((12 * 6 * n * n * n / 2) as f64)?;
        let (values, vectors) = eigen(k, n);
        // what rounding leaves in the stiffness: of the forces over the difference step (a millionth of the lever arm),
        // and of the eigenvalues of the matrix. Not a fixed share of the stiffest motion: in a long chain of springs
        // the softest motion is held by far less than the stiffest (the share falls as the fourth power of the length)
        let stiffest = values.iter().fold(0.0, |w: f64, v| w.max(v.abs()));
        let least = 1e-9 * size / m.length + 1e-12 * n as f64 * stiffest;


        Ok(values
            .iter()
            .enumerate()
            .filter(|(_, &v)| v <= least)
            .map(|(i, _)| {
                let mut u = vec![0.0; self.bodies.len() * 6];
                for (j, z) in free.iter().enumerate() {
                    u.iter_mut().zip(z).for_each(|(u, z)| *u += z * vectors[j * n + i]);
                }
                self.velocity_of(&m, &u)
            })
            .collect())
    }

    /// Body velocities when drive `joint` moves at unit speed and every other drive is held (the smallest motion
    /// where something else is free). `None` when the joints do not allow it.
    pub fn velocity(&self, joint: usize) -> Result<Option<Velocity>, Error> {
        if !matches!(self.joints.get(joint), Some(Joint::Drive { .. } | Joint::Turn { .. })) {
            return Ok(None);
        }
        let m = self.metric();
        let (rows, first) = self.rows(&m);
        let Some(&row) = first.get(joint) else { return Ok(None) };
        let rhs: Vec<f64> = (0..rows.len()).map(|i| f64::from(u8::from(i == row))).collect();
        let u = self.factor(&rows)?.solve(&rhs);
        let met = rows.iter().zip(&rhs).all(|(r, want)| (r.grad.iter().map(|(i, g)| dot_all(g, &u[i * 6..i * 6 + 6])).sum::<f64>() - want).abs() < 1e-6);
        Ok(met.then(|| self.velocity_of(&m, &u)))
    }

    /// How fast a spring shortens, or a torsion bar winds up, at body velocities `v`.
    pub fn element_rate(&self, v: &Velocity, element: usize) -> f64 {
        match self.elements.get(element) {
            Some(&Element::Strut { a, b, .. }) => -dot(unit(sub(self.point(a), self.point(b))), sub(self.point_velocity(v, a), self.point_velocity(v, b))),
            Some(&Element::Torsion { a, b, axis, .. }) => {
                let w = |i: Option<usize>| i.and_then(|i| v.get(i)).map_or([0.0; 3], |v| [v[3], v[4], v[5]]);
                dot(sub(w(a), w(b)), self.winding(a, b, axis))
            }
            Some(&Element::Support { at, normal, .. }) => -dot(normal, self.point_velocity(v, at)),
            None => 0.0,
        }
    }
}

fn dot_all(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Eigenvalues and eigenvectors (by columns) of a symmetric matrix, by Jacobi's rotations.
pub(crate) fn eigen(mut a: Vec<f64>, n: usize) -> (Vec<f64>, Vec<f64>) {
    let mut v = vec![0.0; n * n];
    (0..n).for_each(|i| v[i * n + i] = 1.0);
    let whole: f64 = dot_all(&a, &a);
    for _ in 0..12 {
        let off: f64 = (0..n).map(|i| (0..n).filter(|&j| j != i).map(|j| a[i * n + j] * a[i * n + j]).sum::<f64>()).sum();
        if off <= 1e-28 * whole {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = a[p * n + q];
                if apq == 0.0 {
                    continue;
                }
                let tau = (a[q * n + q] - a[p * n + p]) / (2.0 * apq);
                let t = tau.signum() / (tau.abs() + tau.hypot(1.0));
                let c = 1.0 / t.hypot(1.0);
                let s = t * c;
                for k in 0..n {
                    let (x, y) = (a[k * n + p], a[k * n + q]);
                    (a[k * n + p], a[k * n + q]) = (c * x - s * y, s * x + c * y);
                }
                for k in 0..n {
                    let (x, y) = (a[p * n + k], a[q * n + k]);
                    (a[p * n + k], a[q * n + k]) = (c * x - s * y, s * x + c * y);
                    let (x, y) = (v[k * n + p], v[k * n + q]);
                    (v[k * n + p], v[k * n + q]) = (c * x - s * y, s * x + c * y);
                }
            }
        }
    }
    ((0..n).map(|i| a[i * n + i]).collect(), v)
}

/// Solves a symmetric positive definite system; `None` when it is not one.
fn cholesky_solve(mut a: Vec<f64>, b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    for i in 0..n {
        for j in 0..=i {
            let s: f64 = a[i * n + j] - (0..j).map(|k| a[i * n + k] * a[j * n + k]).sum::<f64>();
            if i == j {
                if s.is_nan() || s <= 0.0 {
                    return None;
                }
                a[i * n + i] = s.sqrt();
            } else {
                a[i * n + j] = s / a[j * n + j];
            }
        }
    }
    let mut x = b.to_vec();
    for i in 0..n {
        x[i] = (x[i] - (0..i).map(|k| a[i * n + k] * x[k]).sum::<f64>()) / a[i * n + i];
    }
    for i in (0..n).rev() {
        x[i] = (x[i] - (i + 1..n).map(|k| a[k * n + i] * x[k]).sum::<f64>()) / a[i * n + i];
    }
    Some(x)
}
