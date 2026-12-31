//! Tyres on a road surface.
//!
//! Each tyre is a wheel of radius `radius` on a body, a circle in the plane square to its spin axis. Its contact is the
//! point of the road nearest the wheel centre in that plane (the road's section by the wheel's plane against the
//! circle). Where that point is closer than the radius, the tyre pushes along the road's normal there with its radial
//! stiffness times the depth (how far the rim reaches past the road, along that normal) plus its damping times the rate
//! the depth grows, never pulling; where it is not, the tyre is off the road and nothing acts. On a level road this is
//! the lowest point of the rim; on a kerb or a bump it is the point of the road the rim meets first, which may be ahead
//! of the wheel and high up its face.
//!
//! Along and across the road the forces come from the slip by the Magic Formula of Pacejka in its basic form (Bakker,
//! Nyborg and Pacejka 1987; Pacejka, Tyre and Vehicle Dynamics), one curve each way,
//! `F = D sin(C atan(B x - E (B x - atan(B x))))` with the peak `D = mu Fz` (so the slope at nothing, the slip
//! stiffness, is `B C mu Fz`): along, `x` is the slip ratio `kappa`; across, `x` is the tangent of the slip angle. With
//! both slips at once the slips are taken as parts of the slip at each curve's peak, the curve is read at the
//! combined part and the force shared in proportion (normalised slip). No camber thrust, rolling resistance or
//! self-aligning moment.
//!
//! The slips the curves read are not taken from the motion at once but through the deflection of the tyre's contact
//! (Pacejka, Tyre and Vehicle Dynamics, the single contact point transient model with relaxation lengths): along and
//! across the road the contact's deflections `u`, `v` follow `du/dt = -Vsx - |Vx| u / sigma_x` and
//! `dv/dt = -Vsy - |Vx| v / sigma_y`, `Vs` the slip velocity of the tyre's material at the contact and `Vx` the
//! forward speed, and the slips are `kappa = u / sigma_x` and `tan(alpha) = v / sigma_y`. At speed the slips follow
//! the motion over the relaxation length; at a standstill the contact is a spring (`B C mu Fz / sigma` per unit of
//! deflection) that holds the wheel where it stands, as a tyre's grip does. Below `low_speed` a damping, fading out as
//! `(1 + cos(pi |Vx| / low_speed)) / 2`, acts against the slip velocity to settle that spring. A patch reports both the
//! wheel's own slips (from its motion) and those the curves read (from the deflections).

use crate::dynamics::Profile;
use crate::{add, cross, dot, norm, scale, sub, unit, V3};

/// One Magic Formula curve: `D sin(C atan(B x - E (B x - atan(B x))))`, `D = mu` times the load.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Curve {
    pub b: f64,
    pub c: f64,
    pub e: f64,
    pub mu: f64,
}

impl Curve {
    /// The force at load `load` and slip `x`.
    pub fn force(&self, load: f64, x: f64) -> f64 {
        let bx = self.b * x;
        self.mu * load * (self.c * (bx - self.e * (bx - bx.atan())).atan()).sin()
    }

    /// Whether the curve rises to one peak and stays above nothing past it: `B` and `mu` more than 0, `C` from 1 to 2
    /// (not either end), `E` less than 1.
    pub fn is_valid(&self) -> bool {
        self.b > 0.0 && self.mu > 0.0 && self.c > 1.0 && self.c < 2.0 && self.e < 1.0 && [self.b, self.c, self.e, self.mu].iter().all(|x| x.is_finite())
    }

    /// The slip of the peak force: where `B x - E (B x - atan(B x))` is `tan(pi / 2C)` (it rises with `x` for
    /// `E < 1`).
    pub fn peak(&self) -> f64 {
        let goal = (std::f64::consts::FRAC_PI_2 / self.c).tan();
        let shape = |x: f64| {
            let bx = self.b * x;
            bx - self.e * (bx - bx.atan())
        };
        let mut high = 1.0 / self.b;
        for _ in 0..200 {
            if shape(high) >= goal {
                break;
            }
            high *= 2.0;
        }
        let mut low = 0.0;
        for _ in 0..100 {
            let mid = 0.5 * (low + high);
            if shape(mid) < goal {
                low = mid;
            } else {
                high = mid;
            }
        }
        0.5 * (low + high)
    }
}

/// A tyre's properties.
#[derive(Clone, Debug)]
pub struct Tyre {
    /// Unloaded radius.
    pub radius: f64,
    /// Radial stiffness (force per depth) and damping (force per rate of depth).
    pub stiffness: f64,
    pub damping: f64,
    /// Along the road (slip ratio) and across it (tangent of the slip angle).
    pub along: Curve,
    pub across: Curve,
    /// Below this forward speed the low-speed damping acts (and the tyre says it is slow).
    pub low_speed: f64,
    /// N s/mm at a standstill, fading to nothing at `low_speed`.
    pub low_speed_damping: f64,
    /// Relaxation lengths along and across (mm).
    pub relaxation: [f64; 2],
    /// Where the curves were fitted: loads from the first to the second, slip angles up to `slip_angle` (radians) and
    /// slip ratios up to `slip_ratio` in size.
    pub loads: [f64; 2],
    pub slip_angle: f64,
    pub slip_ratio: f64,
}

/// Which limits of its fit a tyre is past.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Outside {
    pub load: bool,
    pub slip_angle: bool,
    pub slip_ratio: bool,
    /// Slower than `low_speed` while on the road.
    pub speed: bool,
    /// The rim meets the road in two places at once (a step, a pothole's edges): only the nearer one acts.
    pub two_points: bool,
}

impl Outside {
    pub fn any(&self) -> bool {
        self.load || self.slip_angle || self.slip_ratio || self.speed || self.two_points
    }

    pub fn or(self, o: Outside) -> Outside {
        Outside {
            load: self.load || o.load,
            slip_angle: self.slip_angle || o.slip_angle,
            slip_ratio: self.slip_ratio || o.slip_ratio,
            speed: self.speed || o.speed,
            two_points: self.two_points || o.two_points,
        }
    }
}

impl Tyre {
    /// Force along and across the road (`Fx`, `Fy`) at load `load`, slip ratio `kappa` and slip angle's tangent
    /// `tan_alpha`: normalised slip.
    pub fn slip_forces(&self, load: f64, kappa: f64, tan_alpha: f64) -> (f64, f64) {
        let (xm, ym) = (self.along.peak(), self.across.peak());
        let (sx, sy) = (kappa / xm, tan_alpha / ym);
        let s = sx.hypot(sy);
        if s.is_nan() || s == 0.0 || load <= 0.0 {
            return (0.0, 0.0);
        }
        (self.along.force(load, s * xm) * sx / s, self.across.force(load, s * ym) * sy / s)
    }

    /// Whether everything is a number and in range.
    pub fn is_valid(&self) -> bool {
        let positive = [self.radius, self.stiffness, self.low_speed, self.slip_angle, self.slip_ratio, self.relaxation[0], self.relaxation[1]].iter().all(|x| x.is_finite() && *x > 0.0);
        positive
            && self.damping.is_finite()
            && self.damping >= 0.0
            && self.low_speed_damping.is_finite()
            && self.low_speed_damping >= 0.0
            && self.along.is_valid()
            && self.across.is_valid()
            && self.loads.iter().all(|x| x.is_finite() && *x >= 0.0)
            && self.loads[0] < self.loads[1]
            && self.slip_angle < std::f64::consts::FRAC_PI_2
    }
}

/// The road: its height along x, the same across y.
#[derive(Clone, Debug)]
pub enum Surface {
    Level(f64),
    /// Heights at stations along x, a monotone cubic between them (as a road input in time), level beyond the ends.
    Profile(Profile),
}

impl Surface {
    /// Height and slope (rise per unit of x) at `x`.
    pub fn at(&self, x: f64) -> (f64, f64) {
        match self {
            Surface::Level(h) => (*h, 0.0),
            Surface::Profile(p) => {
                let (h, s, _) = p.at(x, x);
                (h, s)
            }
        }
    }

    /// The point on the surface under `x, y` and the upward unit normal there.
    pub fn under(&self, x: f64, y: f64) -> (V3, V3) {
        let (h, s) = self.at(x);
        ([x, y, h], unit([-s, 0.0, 1.0]))
    }
}

/// A tyre where it meets the road, at one time.
#[derive(Clone, Copy, Debug, Default)]
pub struct Patch {
    pub in_contact: bool,
    /// On the surface, below the wheel's lowest point (that point itself when off the road).
    pub at: V3,
    pub normal: V3,
    /// Along the road (the wheel's heading) and across it (to the left), in the surface's plane.
    pub forward: V3,
    pub lateral: V3,
    /// How far the lowest point is below the surface (negative: above it).
    pub depth: f64,
    /// Force along the normal, along `forward` and along `lateral`.
    pub load: f64,
    pub fx: f64,
    pub fy: f64,
    /// The wheel's slip ratio and slip angle (radians, positive with the heading to the left of the velocity: such an
    /// angle pushes to the left) from its motion: `-Vsx / |Vx|` and `atan(-Vsy / |Vx|)`, below `low_speed` over
    /// `low_speed` instead of `|Vx|`.
    pub slip_ratio: f64,
    pub slip_angle: f64,
    /// The slip ratio and slip angle the curves read, from the contact's deflections (see the module's notes): they
    /// follow the wheel's slips over the relaxation lengths, and stop growing at `MOST_SLIP`.
    pub transient: [f64; 2],
    pub outside: Outside,
    /// The power the tyre takes out of the motion, beyond what its radial stiffness stores.
    pub lost: f64,
    /// The contact's deflections along and across, and how fast they change.
    pub deflection: [f64; 2],
    pub rates: [f64; 2],
    /// The power going into the deflections (the slip forces from the curves times the deflections' rates): it comes
    /// back as they unwind, or is lost as they relax. Part of `lost`.
    pub deflecting: f64,
    /// How many points of the road were looked at to find the contact (the work it took).
    pub searched: usize,
}

/// How far the slips the deflections give may go (a slip ratio of 1, a slip angle of 45 degrees): beyond, the
/// deflection grows no further (the tyre slides at the curves' force there, however far the wheel itself slips).
pub const MOST_SLIP: f64 = 1.0;

/// How fast the deflections `d` change with slip velocities `slide` at forward speed `speed`.
fn deflecting(tyre: &Tyre, d: [f64; 2], slide: [f64; 2], speed: f64) -> [f64; 2] {
    let mut rates = [0.0; 2];
    for k in 0..2 {
        let sigma = tyre.relaxation[k];
        let mut r = -slide[k] - speed * d[k] / sigma;
        if (d[k] / sigma).abs() >= MOST_SLIP && r * d[k] > 0.0 {
            r = 0.0;
        }
        rates[k] = r;
    }
    rates
}

impl Patch {
    /// The whole force on the wheel, world axes, at `at`.
    pub fn force(&self) -> V3 {
        add(add(scale(self.normal, self.load), scale(self.forward, self.fx)), scale(self.lateral, self.fy))
    }

    /// What the radial stiffness stores.
    pub fn stored(&self, tyre: &Tyre) -> f64 {
        if self.depth > 0.0 {
            0.5 * tyre.stiffness * self.depth * self.depth
        } else {
            0.0
        }
    }
}

/// Where a wheel with centre `c` and spin axis `a` meets `surface`.
pub(crate) struct Meeting {
    /// The point of the rim nearest the road.
    pub(crate) rim: V3,
    /// How far the rim reaches past the road, along `normal` (negative: the clearance).
    pub(crate) depth: f64,
    pub(crate) normal: V3,
    /// The point of the road the rim meets.
    pub(crate) at: V3,
    pub(crate) two_points: bool,
    /// Points of the road looked at.
    pub(crate) searched: usize,
}

/// A stretch of road by the nearest it can come to the wheel's centre (nearest first), its level and block.
struct Stretch(f64, usize, usize);

impl PartialEq for Stretch {
    fn eq(&self, o: &Self) -> bool {
        self.0.total_cmp(&o.0).is_eq()
    }
}
impl Eq for Stretch {}
impl PartialOrd for Stretch {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Stretch {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        o.0.total_cmp(&self.0)
    }
}

/// How many points of the wheel's plane are tried on a profiled road, besides its stations, before the nearest is
/// refined.
const TRIES: usize = 64;

/// Where the wheel meets the road: the point of the road's section by the wheel's plane nearest the centre. `None`
/// with the wheel's plane within a few degrees of the road (lying flat on it).
///
/// On a profiled road the plane is tried at `TRIES` points across the wheel and at every station of the road that
/// could be nearer than the nearest of those: between two stations the road is no higher than the higher of them
/// (the cubic is monotone there), which bounds how near a stretch can come; the stretches are halved from the whole
/// road down (by the highest station of each aligned block), leaving out every one that cannot come nearer. Each
/// hollow of the distance among the tries is refined. `searched` counts the points tried, and a tenth of the
/// stretches looked at.
pub(crate) fn meeting(tyre: &Tyre, surface: &Surface, c: V3, a: V3) -> Option<Meeting> {
    let r = tyre.radius;
    // in the wheel's plane: `ahead` level and square to the axis, `up` square to both
    let up = sub([0.0, 0.0, 1.0], scale(a, a[2]));
    if norm(up) < 0.1 {
        return None;
    }
    let up = unit(up);
    let ahead = cross(a, up);
    let profile = match surface {
        Surface::Level(h) => {
            // the section is a level line: its nearest point is straight down the plane
            let s = (c[2] - h) / up[2];
            let at = sub(c, scale(up, s));
            let n = [0.0, 0.0, 1.0];
            return Some(Meeting { rim: sub(c, scale(up, r)), depth: (r - s) * up[2], normal: n, at, two_points: false, searched: 1 });
        }
        Surface::Profile(p) => p,
    };
    let searched = std::cell::Cell::new(0usize);
    // the road's section: at `u` along `ahead`, the depth `s` below the centre along `up` where the plane meets it
    let mut guess = 0.0;
    let mut below = |u: f64| -> f64 {
        searched.set(searched.get() + 1);
        let mut s = guess;
        for _ in 0..30 {
            let x = c[0] + u * ahead[0] - s * up[0];
            let (h, slope, _) = profile.at(x, x);
            let miss = c[2] - s * up[2] - h;
            let rate = up[2] - slope * up[0];
            if rate.abs() < 1e-9 {
                break;
            }
            let step = miss / rate;
            s += step;
            if step.abs() <= 1e-13 * r {
                break;
            }
        }
        guess = s;
        s
    };
    // the distance from the centre in the plane, negative where the centre is below the road
    let mut reach = |u: f64| {
        let s = below(u);
        (s.signum() * u.hypot(s), s)
    };
    let mut tries: Vec<(f64, f64)> = (0..=TRIES)
        .map(|k| {
            let u = r * (2.0 * k as f64 / TRIES as f64 - 1.0);
            (u, reach(u).0)
        })
        .collect();
    let best = tries.iter().fold(f64::INFINITY, |w, t| w.min(t.1));
    if ahead[0].abs() > 1e-3 && best.is_finite() {
        // the nearest a stretch of road from `x0` to `x1` no higher than `top` can come: the nearest point of the
        // plane's region `s >= s0`, `x0 - c_x <= w <= x1 - c_x` (`w = u ahead_x - s up_x`, how far along x a
        // point of the plane is from the centre)
        let (ax, ux) = (ahead[0], up[0]);
        let gg = ax * ax + ux * ux;
        let nearest = |x0: f64, x1: f64, top: f64| -> f64 {
            let (lo, hi, s0) = (x0 - c[0], x1 - c[0], (c[2] - top) / up[2]);
            let w = |u: f64, s: f64| u * ax - s * ux;
            let inside = |u: f64, s: f64| s >= s0 - 1e-12 * r && (lo - 1e-12 * r..=hi + 1e-12 * r).contains(&w(u, s));
            if inside(0.0, 0.0) {
                return f64::NEG_INFINITY;
            }
            let mut out = f64::INFINITY;
            let mut try_point = |u: f64, s: f64| {
                if inside(u, s) {
                    out = out.min(u.hypot(s));
                }
            };
            // the foot on each edge, and the corners
            try_point(0.0, s0);
            for edge in [lo, hi] {
                try_point(edge * ax / gg, -edge * ux / gg);
                try_point((edge + s0 * ux) / ax, s0);
            }
            out
        };
        let (xs, zs) = profile.stations();
        let n = xs.len();
        // nearest first: the stretch that could come nearest is looked into first, its stations tried, and the
        // nearest found so far leaves out every stretch that cannot come nearer
        let mut best = best;
        let mut blocks = std::collections::BinaryHeap::new();
        let visit = |level: usize, m: usize, blocks: &mut std::collections::BinaryHeap<Stretch>| {
            let first = m << level;
            if first + 1 < n {
                let last = ((m + 1) << level).min(n - 1);
                blocks.push(Stretch(nearest(xs[first], xs[last], profile.peak(level, m)), level, m));
            }
        };
        visit(profile.levels() - 1, 0, &mut blocks);
        let mut visited = 0usize;
        let mut tried = std::collections::HashSet::new();
        while let Some(Stretch(bound, level, m)) = blocks.pop() {
            if bound >= best - 1e-9 * r {
                break;
            }
            visited += 1;
            if level > 0 {
                visit(level - 1, 2 * m, &mut blocks);
                visit(level - 1, 2 * m + 1, &mut blocks);
                continue;
            }
            // its two stations and theirs either side, so that a hollow at either is refined between its neighbours
            for k in m.saturating_sub(1)..(m + 3).min(n) {
                // the point of the plane at that station's height and place (one past the reach of the nearest try
                // only bounds its piece)
                let s = (c[2] - zs[k]) / up[2];
                let u = (xs[k] - c[0] + s * up[0]) / ahead[0];
                if u.abs() <= best.abs() && tried.insert(k) {
                    let d = reach(u).0;
                    best = best.min(d);
                    tries.push((u, d));
                }
            }
        }
        searched.set(searched.get() + visited / 10);
        tries.sort_by(|a, b| a.0.total_cmp(&b.0));
        tries.dedup_by(|a, b| (a.0 - b.0).abs() <= 1e-12 * r);
    }
    let found: Vec<f64> = tries.iter().map(|t| t.1).collect();
    // every hollow of the distance among the tries, nearest first, refined by golden sections between its neighbours
    let mut hollows: Vec<usize> = (0..found.len()).filter(|&i| (i == 0 || found[i] <= found[i - 1]) && (i + 1 == found.len() || found[i] <= found[i + 1])).collect();
    hollows.sort_by(|&i, &j| found[i].total_cmp(&found[j]));
    let g = 0.5 * (5f64.sqrt() - 1.0);
    let mut refine = |k: usize| -> (f64, f64) {
        let (mut lo, mut hi) = (tries[k.saturating_sub(1)].0, tries[(k + 1).min(tries.len() - 1)].0);
        let (mut x1, mut x2) = (hi - g * (hi - lo), lo + g * (hi - lo));
        let (mut f1, mut f2) = (reach(x1).0, reach(x2).0);
        for _ in 0..80 {
            if hi - lo <= 1e-12 * r {
                break;
            }
            if f1 < f2 {
                (hi, x2, f2) = (x2, x1, f1);
                x1 = hi - g * (hi - lo);
                f1 = reach(x1).0;
            } else {
                (lo, x1, f1) = (x1, x2, f2);
                x2 = lo + g * (hi - lo);
                f2 = reach(x2).0;
            }
        }
        let u = 0.5 * (lo + hi);
        let d = reach(u).0;
        if d <= found[k] { (d, u) } else { (found[k], tries[k].0) }
    };
    // the nearest refined; another is refined only where it could come nearer than that, or reach the road where its
    // tries do not (the nearest its stretch of road can come: no nearer along the plane than its tries' span, and no
    // higher than the road's highest station there)
    let Some(&nearest_try) = hollows.first() else { return None };
    let mut refined = vec![refine(nearest_try)];
    let spread = r * up[0].abs();
    for &k in hollows.iter().skip(1).take(16) {
        if found[k] >= 1.1 * r {
            continue;
        }
        let (lo, hi) = (tries[k.saturating_sub(1)].0, tries[(k + 1).min(tries.len() - 1)].0);
        let along = if lo <= 0.0 && hi >= 0.0 { 0.0 } else { lo.abs().min(hi.abs()) };
        let (xa, xb) = (c[0] + (lo * ahead[0]).min(hi * ahead[0]) - spread, c[0] + (lo * ahead[0]).max(hi * ahead[0]) + spread);
        let (top, blocks) = profile.top(xa, xb);
        searched.set(searched.get() + blocks / 10);
        let bound = along.hypot(((c[2] - top) / up[2]).max(0.0));
        let nearest_now = refined.iter().fold(f64::INFINITY, |w, x| w.min(x.0));
        if bound < nearest_now || (found[k] >= r && bound < r) {
            refined.push(refine(k));
        } else {
            refined.push((found[k], tries[k].0));
        }
    }
    refined.sort_by(|a, b| a.0.total_cmp(&b.0));
    let &(_, u) = refined.first()?;
    // another place, apart from the nearest, where the rim reaches the road
    let two_points = refined.iter().skip(1).any(|&(d, v)| d < r && (v - u).abs() > 1e-3 * r);
    let (d, s) = reach(u);
    let at = sub(add(c, scale(ahead, u)), scale(up, s));
    let (_, slope, _) = profile.at(at[0], at[0]);
    let n = unit([-slope, 0.0, 1.0]);
    // from the road to the centre
    let toward = if d.abs() > 1e-12 * r { scale(sub(c, at), 1.0 / d) } else { up };
    Some(Meeting { rim: sub(c, scale(toward, r)), depth: (r - d) * dot(toward, n), normal: n, at, two_points, searched: searched.get() })
}

/// The tyre on wheel centre `c` with spin axis `a` (unit, to the left of the heading), the wheel moving with
/// velocity `v` of its centre and angular velocity `w`.
pub fn patch(tyre: &Tyre, surface: &Surface, c: V3, a: V3, v: V3, w: V3, deflection: [f64; 2]) -> Patch {
    // off the road the contact's deflections relax over their lengths at the speed (at least `low_speed`)
    let relax = |n: V3| {
        let forward = unit(cross(a, n));
        let speed = dot(v, forward).abs().max(tyre.low_speed);
        [0, 1].map(|k| -speed * deflection[k] / tyre.relaxation[k])
    };
    // (a time step may carry a deflection a little past `MOST_SLIP`: the curves are read at no more)
    let slip = [0, 1].map(|k| (deflection[k] / tyre.relaxation[k]).clamp(-MOST_SLIP, MOST_SLIP));
    let read = [slip[0], slip[1].atan()];
    let Some(Meeting { rim, depth, normal: n, at, two_points, searched }) = meeting(tyre, surface, c, a) else {
        return Patch { at: c, deflection, rates: relax([0.0, 0.0, 1.0]), transient: read, searched: 1, ..Patch::default() };
    };
    let forward = unit(cross(a, n));
    let lateral = cross(n, forward);
    let base = Patch { at: if depth > 0.0 { at } else { rim }, normal: n, forward, lateral, depth, deflection, rates: relax(n), transient: read, searched, ..Patch::default() };
    if depth.is_nan() || depth <= 0.0 {
        return base;
    }
    // velocity of the wheel's material where it meets the road
    let vp = add(v, cross(w, sub(at, c)));
    let closing = -dot(n, vp);
    let load = (tyre.stiffness * depth + tyre.damping * closing).max(0.0);
    let vx = dot(v, forward);
    let slide = [dot(vp, forward), dot(vp, lateral)];
    let speed = vx.abs();
    let (curve_x, curve_y) = tyre.slip_forces(load, slip[0], slip[1]);
    let (mut fx, mut fy) = (curve_x, curve_y);
    if speed < tyre.low_speed {
        let c = tyre.low_speed_damping * 0.5 * (1.0 + (std::f64::consts::PI * speed / tyre.low_speed).cos());
        fx -= c * slide[0];
        fy -= c * slide[1];
    }
    // the wheel's own slips, from its motion
    let over = speed.max(tyre.low_speed);
    let (slip_ratio, slip_angle) = (-slide[0] / over, (-slide[1] / over).atan());
    let outside = Outside {
        load: load < tyre.loads[0] || load > tyre.loads[1],
        slip_angle: slip_angle.abs().max(read[1].abs()) > tyre.slip_angle,
        slip_ratio: slip_ratio.abs().max(read[0].abs()) > tyre.slip_ratio,
        speed: speed < tyre.low_speed,
        two_points,
    };
    let rates = deflecting(tyre, deflection, slide, speed);
    let deflecting = curve_x * rates[0] + curve_y * rates[1];
    let mut out = Patch { in_contact: true, load, fx, fy, slip_ratio, slip_angle, outside, rates, deflecting, ..base };
    // the rate the depth grows as the wheel moves (on a curved road the surface under it turns as well), by central
    // differences along the motion, so that the stored energy's rate is exact
    let speed = norm(v).max(tyre.radius * norm(w));
    let grows = if speed > 0.0 {
        let h = 1e-6 * tyre.radius / speed;
        let depth_at = |s: f64| {
            let turned = add(a, scale(cross(w, a), s));
            meeting(tyre, surface, add(c, scale(v, s)), unit(turned)).map_or(f64::NAN, |m| m.depth)
        };
        (depth_at(h) - depth_at(-h)) / (2.0 * h)
    } else {
        0.0
    };
    out.lost = -dot(out.force(), vp) - tyre.stiffness * depth * if grows.is_finite() { grows } else { closing };
    out
}
