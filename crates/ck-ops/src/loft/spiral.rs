//! The twisted loft: two polygon sections on parallel planes, joined while they turn about the plane normal. The centre of
//! the section moves on the straight line between the two area centroids (sections one above the other turn about the axis
//! through them; a sideways offset shears the loft). Each corner runs on a spiral (radius and angle both linear in the height)
//! and every wall is ruled between two neighbouring spirals, so a section at any height is the polygon, scaled and turned.
//! With `twist` the loft turns the second section by that angle; each corner takes the turn nearest to it that lands on a
//! corner of the second section. A twist that makes the sides cross at some height is refused (checked on the sections), and
//! [`Spiral::volume`] (the integral of the section area) is the independent volume the built solid must match.
//! The rails are fitted splines of the spirals (clamped at both ends with the exact end tangents), sampled finely enough
//! that the fit's error is far below the kernel's tolerance.

use super::guides::GuideRail;
use super::stations::{Chain, Stations};
use super::{smooth, LoftError};
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::Vec3;
use std::f64::consts::{PI, TAU};

/// Spans of a fitted spiral rail per full turn of it (at least [`MIN_SPANS`] in all).
const SPANS_PER_TURN: f64 = 192.0;
const MIN_SPANS: usize = 64;

fn refuse(detail: &str, hint: &str) -> LoftError {
    LoftError::failed(detail, hint)
}

fn wrap(a: f64) -> f64 {
    PI - (PI - a).rem_euclid(TAU)
}

pub struct Spiral {
    pub st: Stations,
    pub rails: Vec<Option<GuideRail>>,
    /// The volume of the twisted solid from its definition (the integral of the section area over the height), independent of
    /// the surfaces built: the loft refuses a body whose measured volume does not match it.
    pub volume: f64,
    /// Set where sections whose corners can pair exactly were not turned by the twist asked for.
    pub off: Option<TwistOff>,
}

/// A twist the corners cannot pair at, degrees: the average turn that was built, and the turns at which every corner lands on
/// its partner by the same angle (in `(-180, 180]`, never empty; a whole turn more or less pairs them the same way).
#[derive(Debug, Clone, PartialEq)]
pub struct TwistOff {
    pub built: f64,
    pub pairs: Vec<f64>,
}

/// The average turn may differ from the twist, and the corners' turns from each other in an exact pairing, by this much
/// (degrees).
const TWIST_OFF_DEG: f64 = 0.5;

/// Area centroid of a closed polygon chain (corners = piece starts) in the plane of normal `n`.
fn area_centroid(c: &Chain, n: Vec3) -> Vec3 {
    let pts: Vec<Vec3> = c.pieces.iter().map(|p| p.g.start()).collect();
    let o = pts[0];
    let (mut a, mut m) = (0.0, Vec3::new(0.0, 0.0, 0.0));
    for i in 1..pts.len().saturating_sub(1) {
        let (p, q) = (pts[i] - o, pts[i + 1] - o);
        let w = p.cross(q).dot(n);
        a += w;
        m = m + (p + q) * (w / 3.0);
    }
    if a.abs() < 1e-300 {
        return c.centroid();
    }
    o + m / a
}

/// The section of the twisted loft at the height fraction `f`: corner `i` at radius `a0.r + (a1.r - a0.r) f` and angle
/// `a0.t + turn f` about the moving centre (plane coordinates).
struct Sections {
    a0: Vec<(f64, f64)>,
    a1: Vec<(f64, f64)>,
    turn: Vec<f64>,
}

impl Sections {
    fn at(&self, f: f64) -> Vec<[f64; 2]> {
        (0..self.a0.len())
            .map(|i| {
                let (r, t) = (self.a0[i].0 + (self.a1[i].0 - self.a0[i].0) * f, self.a0[i].1 + self.turn[i] * f);
                [r * t.cos(), r * t.sin()]
            })
            .collect()
    }
    fn area(&self, f: f64) -> f64 {
        let p = self.at(f);
        let n = p.len();
        (0..n).map(|i| p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1]).sum::<f64>() / 2.0
    }
    fn max_turn(&self) -> f64 {
        self.turn.iter().fold(0.0f64, |m, t| m.max(t.abs()))
    }
    /// The integral of the section area over `f` in 0..1 (composite Simpson; the area is a smooth function of `f`).
    fn area_integral(&self) -> f64 {
        let m = 2 * (256 + (self.max_turn() / TAU * 512.0).ceil() as usize);
        let h = 1.0 / m as f64;
        let mut s = self.area(0.0) + self.area(1.0);
        for k in 1..m {
            s += self.area(k as f64 * h) * if k % 2 == 1 { 4.0 } else { 2.0 };
        }
        s * h / 3.0
    }
    /// Every section between the two ends must be a simple polygon of the same orientation: the twist must not make a side
    /// cross another (the walls would pass through each other) nor fold a side to nothing.
    fn check_simple(&self, size: f64) -> Result<(), LoftError> {
        let a0 = self.area(0.0);
        let m = 64 + (self.max_turn() / TAU * 256.0).ceil() as usize;
        let tol = 1e-9 * size.max(1.0);
        let crossed = |pct: f64| {
            refuse(
                &format!("the twist makes the sides of the loft cross each other (at {pct:.0} % of the way from the first section to the second)"),
                "reduce the twist, or use sections with the same number of corners turned by about the twist (each corner of the first section should turn onto a corner of the second by roughly the same angle)",
            )
        };
        for k in 0..=m {
            let f = k as f64 / m as f64;
            let a = self.area(f);
            if a * a0 <= 0.0 || a.abs() < 1e-6 * a0.abs() {
                return Err(crossed(f * 100.0));
            }
            let p = self.at(f);
            let n = p.len();
            for i in 0..n {
                let (a, b) = (p[i], p[(i + 1) % n]);
                if (b[0] - a[0]).hypot(b[1] - a[1]) < tol {
                    return Err(crossed(f * 100.0));
                }
                for j in i + 2..n {
                    if i == 0 && j == n - 1 {
                        continue;
                    }
                    if segments_meet(a, b, p[j], p[(j + 1) % n], tol) {
                        return Err(crossed(f * 100.0));
                    }
                }
            }
        }
        Ok(())
    }
}

/// The closed segments `ab` and `cd` meet (or pass within `tol` of each other at an end).
fn segments_meet(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2], tol: f64) -> bool {
    let cross = |o: [f64; 2], p: [f64; 2], q: [f64; 2]| (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0]);
    let (d1, d2, d3, d4) = (cross(c, d, a), cross(c, d, b), cross(a, b, c), cross(a, b, d));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let near = |p: [f64; 2], s: [f64; 2], e: [f64; 2]| {
        let (vx, vy) = (e[0] - s[0], e[1] - s[1]);
        let l2 = vx * vx + vy * vy;
        let t = if l2 > 0.0 { (((p[0] - s[0]) * vx + (p[1] - s[1]) * vy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        (p[0] - s[0] - t * vx).hypot(p[1] - s[1] - t * vy) <= tol
    };
    near(a, c, d) || near(b, c, d) || near(c, a, b) || near(d, a, b)
}

/// Stations and rails of a twisted loft of `chains` (two closed polygons) turning by `twist` radians about their common axis.
pub fn stations(chains: Vec<Chain>, twist: f64) -> Result<Spiral, LoftError> {
    let hint = "use two closed polygons (straight sides only) in parallel planes";
    if chains.len() != 2 || chains.iter().any(|c| !c.closed || c.pieces.is_empty() || c.is_point()) {
        return Err(refuse("a twisted loft joins exactly two closed polygon sections", hint));
    }
    if chains.iter().any(|c| !c.pieces.iter().all(|p| p.g.is_line())) {
        return Err(refuse(
            "a twisted loft takes sections with straight sides only, and a section has an arc or curved side",
            "draw the sections with straight sides (short lines can stand in for an arc), or clear the twist",
        ));
    }
    if !twist.is_finite() {
        return Err(refuse("the twist is not a number", "give the twist in degrees"));
    }
    let mut chains = chains;
    let (Some(n0), Some(n1)) = (chains[0].normal().try_normalize(), chains[1].normal().try_normalize()) else {
        return Err(refuse("a section has no area", "redraw the section"));
    };
    if n0.cross(n1).len() > 1e-9 {
        return Err(refuse("a twisted loft's sections must lie on parallel planes, and these planes are not parallel", hint));
    }
    if n1.dot(n0) < 0.0 {
        chains[1] = chains[1].reversed();
    }
    let corners = chains[0].pieces.len().max(chains[1].pieces.len());
    for c in chains.iter_mut() {
        c.split_to(corners);
    }
    let n = corners;
    // the area centroids (the corner mean moves when a side is split to match the corner counts)
    let (c0, c1) = (area_centroid(&chains[0], n0), area_centroid(&chains[1], n0));
    let total = c0.dist(c1);
    let ax = if (c1 - c0).dot(n0) < 0.0 { -n0 } else { n0 };
    let height = (c1 - c0).dot(ax);
    let size = chains.iter().flat_map(|c| c.pieces.iter().map(|p| p.g.length())).fold(0.0f64, f64::max);
    if !(height > 1e-9 * size.max(1.0)) {
        return Err(refuse("the two sections lie in one plane", "put the sections on two different parallel planes"));
    }
    // the sections turn about the plane normal while their centre moves along the line between the two centroids (a
    // sideways offset shears the loft; with the centres one above the other this is the axis through them)
    let x = ax.any_perp().try_normalize().ok_or_else(|| refuse("a section has no area", "redraw the section"))?;
    let y = ax.cross(x);
    let d = c1 - c0;
    let polar = |c: &Chain, o: Vec3| -> Vec<(f64, f64)> {
        c.pieces
            .iter()
            .map(|p| {
                let q = p.g.start() - o;
                (q.dot(x).hypot(q.dot(y)), q.dot(y).atan2(q.dot(x)))
            })
            .collect()
    };
    let (a0, a1) = (polar(&chains[0], c0), polar(&chains[1], c1));
    // the corner pairing whose turns are nearest the twist
    let cost = |s: usize| -> f64 { (0..n).map(|i| wrap(a1[(i + s) % n].1 - a0[i].1 - twist).powi(2)).sum() };
    let mut best = 0;
    for s in 1..n {
        if cost(s) < cost(best) - 1e-12 {
            best = s;
        }
    }
    chains[1] = chains[1].rotated(best);
    let a1 = polar(&chains[1], c1);
    let turn: Vec<f64> = (0..n).map(|i| twist + wrap(a1[i].1 - a0[i].1 - twist)).collect();
    if a0.iter().chain(a1.iter()).any(|p| p.0 < 1e-9 * total) {
        return Err(refuse("a corner of a section lies at the section's centre, so it cannot turn about it", "use sections whose corners are all away from their centre"));
    }
    let built = turn.iter().sum::<f64>() / n as f64;
    // Only where the corners can pair exactly -- some way round turns every corner by the same angle, as between like
    // sections -- is another average turn a snapped one. Between unlike sections each corner takes its own turn anyway, and
    // the average is only as near the twist as the shapes allow: nothing to report.
    let off = if (built - twist).abs() > TWIST_OFF_DEG.to_radians() {
        let mut pairs: Vec<f64> = (0..n)
            .filter_map(|s| {
                let d = |i: usize| a1[(i + s) % n].1 - a0[i].1;
                if (1..n).any(|i| wrap(d(i) - d(0)).abs() > TWIST_OFF_DEG.to_radians()) {
                    return None;
                }
                let mean = wrap(d(0) + (1..n).map(|i| wrap(d(i) - d(0))).sum::<f64>() / n as f64);
                let deg = (mean.to_degrees() * 10.0).round() / 10.0;
                // (-180 is 180; `+ 0.0`: a turn that rounds to nothing is 0, not -0)
                Some(if deg <= -180.0 { deg + 360.0 } else { deg + 0.0 })
            })
            .collect();
        pairs.sort_by(f64::total_cmp);
        pairs.dedup();
        (!pairs.is_empty()).then(|| TwistOff { built: (built.to_degrees() * 10.0).round() / 10.0 + 0.0, pairs })
    } else {
        None
    };
    let sec = Sections { a0: a0.clone(), a1: a1.clone(), turn: turn.clone() };
    sec.check_simple(size)?;
    let volume = sec.area_integral().abs() * height;
    let spans = ((turn.iter().fold(0.0f64, |m, t| m.max(t.abs())) / TAU * SPANS_PER_TURN).ceil() as usize).max(MIN_SPANS);
    let mut rails: Vec<Option<GuideRail>> = vec![];
    for i in 0..n {
        let (r0, r1) = (a0[i].0, a1[i].0);
        let (t0, dt) = (a0[i].1, turn[i]);
        let at = |f: f64| -> Vec3 {
            let (r, t) = (r0 + (r1 - r0) * f, t0 + dt * f);
            c0 + d * f + (x * t.cos() + y * t.sin()) * r
        };
        let slope = |f: f64| -> [f64; 3] {
            let (r, t) = (r0 + (r1 - r0) * f, t0 + dt * f);
            let u = x * t.cos() + y * t.sin();
            let w = x * (-t.sin()) + y * t.cos();
            // d/dv, the rail's parameter being the height v = total * f
            let v = (d + u * (r1 - r0) + w * (r * dt)) * (1.0 / total);
            [v.x, v.y, v.z]
        };
        let vs: Vec<f64> = (0..=spans).map(|m| total * m as f64 / spans as f64).collect();
        let mut pts: Vec<[f64; 3]> = vs.iter().map(|v| { let p = at(v / total); [p.x, p.y, p.z] }).collect();
        // the rail ends are the sections' corners exactly
        let (s0, s1) = (chains[0].pieces[i].g.start(), chains[1].pieces[i].g.start());
        pts[0] = [s0.x, s0.y, s0.z];
        pts[spans] = [s1.x, s1.y, s1.z];
        let (deg, kn, ctrl) = smooth::through_ends(&vs, &pts, Some(slope(0.0)), Some(slope(1.0))).map_err(|_| refuse("the spiral rail could not be fitted", "check the sections"))?;
        let curve = BSplineCurve::new(deg, kn, ctrl.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect()).map_err(|_| refuse("the spiral rail could not be fitted", "check the sections"))?;
        rails.push(Some(GuideRail { curve }));
    }
    let tags = chains[0].pieces.iter().map(|p| p.tag.clone()).collect();
    Ok(Spiral { st: Stations { closed: true, tags, chains, ts: vec![0.0, total], dense: vec![] }, rails, volume, off })
}
