//! Closed-profile (region) detection for a sketch - the `profiles` object of
//! a regen sketch result: `{"regions":[{"outer":[seg..],"holes":[[seg..]..]}],
//! "open":bool}` with `seg = {"kind":"line"|"arc"|"spline","tag":<entity id>,
//! "a":[x,y],"b":[x,y]}`.
//!
//! Behaviour pinned by oracle probes (see tests):
//! * all non-construction curves are intersected pairwise and split, giving a
//!   planar arrangement; dangling pieces are pruned (rect + crossing line ->
//!   two regions, the overhangs vanish); exact duplicate pieces are dropped
//!   (a second line over an existing edge, either direction); collinear
//!   overlaps are *not* split (a half-length segment lying on an edge is
//!   ignored; a sketch with `"splitOverlaps": true` splits both lines at the other's ends instead, as Fusion does);
//! * every bounded face of a connected component is a candidate region;
//!   components nested inside faces of other components alternate
//!   region/hole by even-odd depth (3 concentric circles -> ring + disk);
//! * a region's `outer` is the CCW face loop, starting at its lowest
//!   half-edge (pieces numbered in entity order, forward then reverse);
//!   `holes` are the CW outlines of directly nested components (the
//!   reversed CCW outline), regions are ordered by their first half-edge;
//! * circles/ellipses report kind `"arc"` with `a` at angle 0 and `b` at
//!   angle 2π (`[10,-2.4492935982947065e-15]` for r = 10); closed splines
//!   are split at half length; cvsplines report kind `"spline"`;
//! * segment ends are *evaluated* curve points, so they can differ from the
//!   sketch points in the last ulps (oracle: solved rectangle `e3.b.x =
//!   -9.499999902526266` for `p4.x = -9.499999902526271`); the exact
//!   kernel parametrisation is not reproduced yet (tests use 1e-9);
//! * `open` is true iff there is no region but at least one curve.
//!
//! Known gaps: intersection points of arcs/splines are not bit-identical to
//! the kernel's (tests compare with 1e-9 tolerance); cvspline evaluation uses
//! clamped/periodic uniform B-splines; ellipse intersections are sampled.

use super::spline::InterpSpline;
use super::{Sketch, SketchEntity};
use ck_json::Json;
use std::f64::consts::PI;

type P = [f64; 2];

/// `dist(a, b) <= tol`, without the (software-fma) cost of `hypot` for points plainly apart: `hypot >= max(|dx|, |dy|)`.
fn near(a: P, b: P, tol: f64) -> bool {
    !((a[0] - b[0]).abs() > tol || (a[1] - b[1]).abs() > tol) && dist(a, b) <= tol
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn dist(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Curve geometry of one sketch entity, with its own parameter.
#[derive(Debug, Clone)]
pub enum Geom {
    /// `p + d·t`, t ∈ [0,1].
    Line { p: P, d: P },
    /// `c + r(cos θ, sin θ)`.
    Circle { c: P, r: f64 },
    /// `c + u cos θ + v sin θ`.
    Ellipse { c: P, u: P, v: P },
    /// Interpolating spline, parameter = chord length.
    Spline(InterpSpline),
    /// B-spline (control points, degree, knots).
    BSpline { cv: Vec<P>, degree: usize, knots: Vec<f64>, w: Option<Vec<f64>> },
}

impl Geom {
    pub fn eval(&self, t: f64) -> P {
        match self {
            Geom::Line { p, d } => [p[0] + d[0] * t, p[1] + d[1] * t],
            Geom::Circle { c, r } => [c[0] + r * t.cos(), c[1] + r * t.sin()],
            Geom::Ellipse { c, u, v } => [c[0] + u[0] * t.cos() + v[0] * t.sin(), c[1] + u[1] * t.cos() + v[1] * t.sin()],
            Geom::Spline(s) => s.eval(t),
            Geom::BSpline { cv, degree, knots, w } => match w {
                Some(w) => de_boor_rational(cv, w, *degree, knots, t),
                None => de_boor(cv, *degree, knots, t),
            },
        }
    }
    /// First derivative.
    pub fn d1(&self, t: f64) -> P {
        match self {
            Geom::Line { d, .. } => *d,
            Geom::Circle { r, .. } => [-r * t.sin(), r * t.cos()],
            Geom::Ellipse { u, v, .. } => [-u[0] * t.sin() + v[0] * t.cos(), -u[1] * t.sin() + v[1] * t.cos()],
            Geom::Spline(s) => s.at(t, 1),
            Geom::BSpline { .. } => {
                let h = 1e-6;
                let (a, b) = (self.eval(t - h), self.eval(t + h));
                [(b[0] - a[0]) / (2.0 * h), (b[1] - a[1]) / (2.0 * h)]
            }
        }
    }
    /// Second derivative.
    pub fn d2(&self, t: f64) -> P {
        match self {
            Geom::Line { .. } => [0.0, 0.0],
            Geom::Circle { r, .. } => [-r * t.cos(), -r * t.sin()],
            Geom::Ellipse { u, v, .. } => [-u[0] * t.cos() - v[0] * t.sin(), -u[1] * t.cos() - v[1] * t.sin()],
            Geom::Spline(s) => s.at(t, 2),
            Geom::BSpline { .. } => {
                let h = 1e-4;
                let (a, m, b) = (self.eval(t - h), self.eval(t), self.eval(t + h));
                [(a[0] - 2.0 * m[0] + b[0]) / (h * h), (a[1] - 2.0 * m[1] + b[1]) / (h * h)]
            }
        }
    }
}

/// A rational B-spline point: de Boor on the weighted control points and the weights, then the division.
fn de_boor_rational(cv: &[P], w: &[f64], p: usize, k: &[f64], t: f64) -> P {
    let wp: Vec<P> = cv.iter().zip(w).map(|(c, w)| [c[0] * w, c[1] * w]).collect();
    let num = de_boor(&wp, p, k, t);
    let den = de_boor(&w.iter().map(|w| [*w, 0.0]).collect::<Vec<P>>(), p, k, t)[0];
    [num[0] / den, num[1] / den]
}

fn de_boor(cv: &[P], p: usize, k: &[f64], t: f64) -> P {
    let n = cv.len();
    let lo = k[p];
    let hi = k[n];
    let t = t.max(lo).min(hi);
    let mut s = p;
    while s + 1 < n && k[s + 1] <= t {
        s += 1;
    }
    let mut d: Vec<P> = (0..=p).map(|j| cv[j + s - p]).collect();
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = j + s - p;
            let den = k[i + p + 1 - r] - k[i];
            let a = if den.abs() < 1e-300 { 0.0 } else { (t - k[i]) / den };
            d[j] = [(1.0 - a) * d[j - 1][0] + a * d[j][0], (1.0 - a) * d[j - 1][1] + a * d[j][1]];
        }
    }
    d[p]
}

/// A trimmed curve (entity) in the arrangement.
#[derive(Debug, Clone)]
struct Curve {
    tag: String,
    kind: &'static str,
    geom: Geom,
    t0: f64,
    t1: f64,
    closed: bool,
}

/// Geometry of an output segment (for consumers such as extrude).
#[derive(Debug, Clone)]
pub struct SegGeom {
    pub geom: Geom,
    /// Parameter at `a` and at `b` (decreasing when traversed in reverse).
    pub ta: f64,
    pub tb: f64,
}

/// One boundary segment of a profile loop.
#[derive(Debug, Clone)]
pub struct Seg {
    pub kind: &'static str,
    pub tag: String,
    pub a: P,
    pub b: P,
    pub curve: SegGeom,
}

impl Seg {
    pub fn to_json(&self) -> Json {
        let pt = |p: P| Json::Arr(vec![Json::Num(p[0]), Json::Num(p[1])]);
        Json::Obj(vec![
            ("kind".into(), Json::Str(self.kind.into())),
            ("tag".into(), Json::Str(self.tag.clone())),
            ("a".into(), pt(self.a)),
            ("b".into(), pt(self.b)),
        ])
    }
    /// Polyline samples from `a` to `b` (inclusive), `n` intervals.
    pub fn sample(&self, n: usize) -> Vec<P> {
        let n = n.max(1);
        (0..=n)
            .map(|i| self.curve.geom.eval(self.curve.ta + (self.curve.tb - self.curve.ta) * i as f64 / n as f64))
            .collect()
    }
}

#[derive(Debug, Clone)]
pub struct Region {
    pub outer: Vec<Seg>,
    pub holes: Vec<Vec<Seg>>,
}

/// The loop as a polygon (each segment sampled, so an arc is a few chords).
fn region_loop_poly(l: &[Seg]) -> Vec<P> {
    let mut out = Vec::new();
    for s in l {
        let pts = s.sample(48);
        out.extend_from_slice(&pts[..pts.len() - 1]);
    }
    out
}

/// Even-odd test of a point against a polygon.
fn region_in_poly(poly: &[P], p: P) -> bool {
    let mut inside = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
            inside = !inside;
        }
    }
    inside
}

impl Region {
    /// Whether the point lies inside the outer loop and inside none of the holes (a point on the boundary is
    /// decided by rounding: pick points well inside).
    pub fn contains(&self, p: [f64; 2]) -> bool {
        region_in_poly(&region_loop_poly(&self.outer), p) && !self.holes.iter().any(|h| region_in_poly(&region_loop_poly(h), p))
    }

    /// A point well inside the region (in its outer loop, in none of its holes): the middle of the widest stretch of a
    /// few horizontal scan lines. `None` for a region with no area.
    pub fn interior_point(&self) -> Option<[f64; 2]> {
        let loops: Vec<Vec<P>> = std::iter::once(region_loop_poly(&self.outer)).chain(self.holes.iter().map(|h| region_loop_poly(h))).collect();
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for q in &loops[0] {
            lo = lo.min(q[1]);
            hi = hi.max(q[1]);
        }
        if !(hi > lo) {
            return None;
        }
        let mut best: Option<(f64, [f64; 2])> = None;
        for k in 1..=15 {
            let y = lo + (hi - lo) * (k as f64 / 16.0 + 0.0137);
            let mut xs: Vec<f64> = Vec::new();
            for poly in &loops {
                for i in 0..poly.len() {
                    let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                    if (a[1] > y) != (b[1] > y) {
                        xs.push(a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]));
                    }
                }
            }
            xs.sort_by(|a, b| a.total_cmp(b));
            for w in xs.chunks_exact(2) {
                let width = w[1] - w[0];
                if best.is_none_or(|(bw, _)| width > bw) {
                    best = Some((width, [(w[0] + w[1]) / 2.0, y]));
                }
            }
        }
        best.filter(|(w, _)| *w > 0.0).map(|(_, p)| p).filter(|p| self.contains(*p))
    }
}

#[derive(Debug, Clone, Default)]
pub struct Profiles {
    pub regions: Vec<Region>,
    /// Faces filled by even-odd nesting (a hole of a region, with its own holes) of a component that
    /// the arrangement cuts into several faces (a ring split by petal outlines ending on it). They are
    /// no regions of the sketch (`regions`, the `profiles` JSON and a whole-sketch extrude are
    /// unchanged) but an id selection can pick them one by one. A plain closed loop (one face) is not here.
    pub fills: Vec<Region>,
    pub open: bool,
}

impl Profiles {
    pub fn to_json(&self) -> Json {
        let lp = |l: &Vec<Seg>| Json::Arr(l.iter().map(|s| s.to_json()).collect());
        Json::Obj(vec![
            (
                "regions".into(),
                Json::Arr(
                    self.regions
                        .iter()
                        .map(|r| {
                            Json::Obj(vec![
                                ("outer".into(), lp(&r.outer)),
                                ("holes".into(), Json::Arr(r.holes.iter().map(lp).collect())),
                            ])
                        })
                        .collect(),
                ),
            ),
            ("open".into(), Json::Bool(self.open)),
        ])
    }
}

fn norm_sweep(mut o: f64) -> f64 {
    // client tn(): sweep in (0, 2π]
    while o <= 1e-12 {
        o += 2.0 * PI;
    }
    while o > 2.0 * PI + 1e-12 {
        o -= 2.0 * PI;
    }
    o
}

fn default_knots(n: usize, p: usize, closed: bool) -> Vec<f64> {
    if closed {
        (0..=n).map(|i| i as f64).collect()
    } else {
        let inner = n - p; // number of spans
        let mut k = vec![0.0; p + 1];
        for i in 1..inner {
            k.push(i as f64 / inner as f64);
        }
        k.extend(std::iter::repeat_n(1.0, p + 1));
        k
    }
}

/// The curve of one sketch entity (construction or not); `None` for points, text and degenerate geometry.
fn curve_of(sk: &Sketch, e: &SketchEntity) -> Option<Curve> {
    let pt = |id: &str| sk.point(id).map(|p| [p.x, p.y]);
    let tag = e.id().to_string();
    let c = match e {
        SketchEntity::Line { p1, p2, .. } => {
            let (Some(a), Some(b)) = (pt(p1), pt(p2)) else { return None };
            if dist(a, b) < 1e-12 {
                return None;
            }
            Curve { tag, kind: "line", geom: Geom::Line { p: a, d: sub(b, a) }, t0: 0.0, t1: 1.0, closed: false }
        }
        SketchEntity::Circle { c, r, .. } => {
            let Some(cc) = pt(c) else { return None };
            if r.abs() < 1e-12 {
                return None;
            }
            Curve { tag, kind: "arc", geom: Geom::Circle { c: cc, r: r.abs() }, t0: 0.0, t1: 2.0 * PI, closed: true }
        }
        SketchEntity::Arc { c, p1, p2, .. } => {
            let (Some(cc), Some(a), Some(b)) = (pt(c), pt(p1), pt(p2)) else { return None };
            let a0 = (a[1] - cc[1]).atan2(a[0] - cc[0]);
            let sw = norm_sweep((b[1] - cc[1]).atan2(b[0] - cc[0]) - a0);
            let r = dist(a, cc);
            if r < 1e-12 {
                return None;
            }
            let closed = (sw - 2.0 * PI).abs() < 1e-9;
            Curve { tag, kind: "arc", geom: Geom::Circle { c: cc, r }, t0: a0, t1: a0 + sw, closed }
        }
        SketchEntity::Ellipse { c, p, r, .. } => {
            let (Some(cc), Some(pp)) = (pt(c), pt(p)) else { return None };
            let u = sub(pp, cc);
            let lu = u[0].hypot(u[1]);
            if lu < 1e-12 {
                return None;
            }
            let v = [-u[1] / lu * r, u[0] / lu * r];
            Curve { tag, kind: "arc", geom: Geom::Ellipse { c: cc, u, v }, t0: 0.0, t1: 2.0 * PI, closed: true }
        }
        SketchEntity::Spline { pts, closed, tangents, .. } => {
            // refused tangents never get here as a curve: the sketch feature fails with the reason (regen.rs)
            let Ok(Some(s)) = super::spline::sketch_spline(pts, *closed, tangents, pt) else { return None };
            let (l, cl) = (s.length(), s.closed);
            Curve { tag, kind: "spline", geom: Geom::Spline(s), t0: 0.0, t1: l, closed: cl }
        }
        SketchEntity::CvSpline { pts, degree, knots, weights, closed, .. } => {
            let mut cv: Vec<P> = pts.iter().filter_map(|p| pt(p)).collect();
            // weights count only when there is one positive finite weight per control point
            let mut w: Option<Vec<f64>> =
                weights.clone().filter(|w| w.len() == cv.len() && w.iter().all(|x| *x > 0.0 && x.is_finite()));
            let p = (*degree as usize).max(1);
            if cv.len() < p + 1 {
                return None;
            }
            // GUESS: closed cvsplines as periodic uniform (wrap p control points).
            let k = if *closed {
                for i in 0..p {
                    let q = cv[i];
                    cv.push(q);
                    if let Some(w) = w.as_mut() {
                        let x = w[i];
                        w.push(x);
                    }
                }
                (0..cv.len() + p + 1).map(|i| i as f64).collect()
            } else {
                knots.clone().filter(|k| k.len() == cv.len() + p + 1).unwrap_or_else(|| default_knots(cv.len(), p, false))
            };
            let (t0, t1) = (k[p], k[cv.len()]);
            Curve { tag, kind: "spline", geom: Geom::BSpline { cv, degree: p, knots: k, w }, t0, t1, closed: *closed }
        }
        SketchEntity::Point { .. } | SketchEntity::Text { .. } => return None,
    };
    Some(c)
}

fn curves_of(sk: &Sketch) -> (Vec<Curve>, bool) {
    let mut out = Vec::new();
    for e in &sk.entities {
        if e.construction() {
            continue;
        }
        if let Some(c) = curve_of(sk, e) {
            out.push(c);
        }
    }
    let any = !out.is_empty();
    (out, any)
}

/// Polyline along one entity (construction entities included) with `n` intervals, in the direction of its
/// parameter (a line from p1 to p2, an arc from p1 counter-clockwise to p2); `None` when the entity is not a curve.
pub fn entity_polyline(sk: &Sketch, id: &str, n: usize) -> Option<Vec<P>> {
    let c = curve_of(sk, sk.entity(id)?)?;
    let n = if c.kind == "line" { 1 } else { n.max(2) };
    Some((0..=n).map(|i| c.geom.eval(c.t0 + (c.t1 - c.t0) * i as f64 / n as f64)).collect())
}

// ---------------------------------------------------------------------------
// intersections

const EPS_T: f64 = 1e-9;

fn add_param(v: &mut Vec<f64>, c: &Curve, t: f64) {
    v.push(t);
    let _ = c;
}

/// Normalise an angle into the arc's parameter range; None when outside.
fn arc_param(c: &Curve, th: f64) -> Option<f64> {
    let span = c.t1 - c.t0;
    let mut d = (th - c.t0) % (2.0 * PI);
    if d < 0.0 {
        d += 2.0 * PI;
    }
    if d > span + 1e-9 {
        if (d - 2.0 * PI).abs() < 1e-9 {
            return Some(c.t0);
        }
        return None;
    }
    Some(c.t0 + d.min(span))
}

fn inter_line_line(a: &Curve, b: &Curve, ta: &mut Vec<f64>, tb: &mut Vec<f64>) {
    let (Geom::Line { p, d }, Geom::Line { p: q, d: e }) = (&a.geom, &b.geom) else { return };
    let den = cross(*d, *e);
    let scale = (d[0].hypot(d[1])) * (e[0].hypot(e[1]));
    if den.abs() <= 1e-12 * scale {
        return; // parallel / collinear: never split (oracle)
    }
    let w = sub(*q, *p);
    let t = cross(w, *e) / den;
    let s = cross(w, *d) / den;
    let tol_t = 1e-9 / d[0].hypot(d[1]).max(1e-300) * 1e3;
    let tol_s = 1e-9 / e[0].hypot(e[1]).max(1e-300) * 1e3;
    if t >= -tol_t && t <= 1.0 + tol_t && s >= -tol_s && s <= 1.0 + tol_s {
        add_param(ta, a, t.max(0.0).min(1.0));
        add_param(tb, b, s.max(0.0).min(1.0));
    }
}

/// A collinear overlap of two lines cuts each at the other's ends that lie inside it (Fusion's sketches split their lines
/// there (when the other line's start is within 5e-7 mm of this one's line, so that the cut and the end are one vertex); the oracle's arrangement ignores collinear overlaps, so this runs only for a sketch with `"splitOverlaps": true`).
fn overlap_line_line(a: &Curve, b: &Curve, ta: &mut Vec<f64>, tb: &mut Vec<f64>) {
    let (Geom::Line { p, d }, Geom::Line { p: q, d: e }) = (&a.geom, &b.geom) else { return };
    let (la, lb) = (d[0].hypot(d[1]), e[0].hypot(e[1]));
    if la < 1e-12 || lb < 1e-12 || cross(*d, *e).abs() > 1e-9 * la * lb || cross(*d, sub(*q, *p)).abs() / la > 5e-7 {
        return;
    }
    let (dd, ee) = (dot(*d, *d), dot(*e, *e));
    let tq = dot(sub(*q, *p), *d) / dd;
    let tq2 = tq + dot(*e, *d) / dd;
    let sp = dot(sub(*p, *q), *e) / ee;
    let sp2 = sp + dot(*d, *e) / ee;
    let (tol_a, tol_b) = (1e-6 / la, 1e-6 / lb);
    // the two share a stretch of positive length (touching ends are the T-junction pass's)
    if tq.max(tq2) <= tol_a || tq.min(tq2) >= 1.0 - tol_a {
        return;
    }
    for t in [tq, tq2] {
        if t > tol_a && t < 1.0 - tol_a {
            add_param(ta, a, t);
        }
    }
    for s in [sp, sp2] {
        if s > tol_b && s < 1.0 - tol_b {
            add_param(tb, b, s);
        }
    }
}

fn inter_line_circle(l: &Curve, c: &Curve, tl: &mut Vec<f64>, tc: &mut Vec<f64>) {
    let (Geom::Line { p, d }, Geom::Circle { c: cc, r }) = (&l.geom, &c.geom) else { return };
    let f = sub(*p, *cc);
    let a = dot(*d, *d);
    let b = 2.0 * dot(f, *d);
    let k = dot(f, f) - r * r;
    let disc = b * b - 4.0 * a * k;
    let len = a.sqrt();
    let tol = 1e-9 * (1.0 + r) * 4.0 * a * 1e3;
    if disc < -tol {
        return;
    }
    let sq = disc.max(0.0).sqrt();
    let mut roots = vec![(-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)];
    if sq < 1e-12 {
        roots.truncate(1);
    }
    let tol_t = 1e-6 / len.max(1e-300);
    for t in roots {
        if t < -tol_t || t > 1.0 + tol_t {
            continue;
        }
        let t = t.max(0.0).min(1.0);
        let q = l.geom.eval(t);
        let th = (q[1] - cc[1]).atan2(q[0] - cc[0]);
        if let Some(u) = arc_param(c, th) {
            tl.push(t);
            tc.push(u);
        }
    }
}

fn inter_circle_circle(a: &Curve, b: &Curve, ta: &mut Vec<f64>, tb: &mut Vec<f64>) {
    let (Geom::Circle { c: c1, r: r1 }, Geom::Circle { c: c2, r: r2 }) = (&a.geom, &b.geom) else { return };
    let dv = sub(*c2, *c1);
    let d = dv[0].hypot(dv[1]);
    if d < 1e-12 {
        return; // concentric: no crossing (equal circles = duplicates)
    }
    let tol = 1e-9 * (1.0 + r1 + r2);
    if d > r1 + r2 + tol || d < (r1 - r2).abs() - tol {
        return;
    }
    let x = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
    let h2 = r1 * r1 - x * x;
    let h = h2.max(0.0).sqrt();
    let ux = [dv[0] / d, dv[1] / d];
    let base = [c1[0] + ux[0] * x, c1[1] + ux[1] * x];
    let mut pts = vec![[base[0] - ux[1] * h, base[1] + ux[0] * h]];
    if h > 1e-9 {
        pts.push([base[0] + ux[1] * h, base[1] - ux[0] * h]);
    }
    for q in pts {
        let t1 = (q[1] - c1[1]).atan2(q[0] - c1[0]);
        let t2 = (q[1] - c2[1]).atan2(q[0] - c2[0]);
        if let (Some(u), Some(v)) = (arc_param(a, t1), arc_param(b, t2)) {
            ta.push(u);
            tb.push(v);
        }
    }
}

fn samples(c: &Curve) -> Vec<(f64, P)> {
    let n = match &c.geom {
        Geom::Line { .. } => 1,
        Geom::Circle { .. } | Geom::Ellipse { .. } => (((c.t1 - c.t0).abs() / (PI / 64.0)).ceil() as usize).max(4),
        Geom::Spline(s) => s.h.len() * 32,
        Geom::BSpline { cv, .. } => cv.len() * 32,
    };
    (0..=n)
        .map(|i| {
            let t = c.t0 + (c.t1 - c.t0) * i as f64 / n as f64;
            (t, c.geom.eval(t))
        })
        .collect()
}

/// A curve's samples and the box of them, made once per curve.
struct Sampled {
    pts: Vec<(f64, P)>,
    bbox: [f64; 4],
}

fn sampled(c: &Curve) -> Sampled {
    let pts = samples(c);
    let mut bbox = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for (_, q) in &pts {
        bbox = [bbox[0].min(q[0]), bbox[1].min(q[1]), bbox[2].max(q[0]), bbox[3].max(q[1])];
    }
    // a non-finite sample: no early out (NaN compares false)
    Sampled { pts, bbox }
}

/// Generic intersection: polyline crossing + Newton refinement on P(s) = Q(t).
fn inter_generic(a: &Curve, b: &Curve, sa: &Sampled, sb: &Sampled, ta: &mut Vec<f64>, tb: &mut Vec<f64>) {
    // Every crossing lies in both polylines' boxes (the padding covers the segment test's 1e-9 end slack), so curves
    // whose sampled boxes are apart cannot cross: skipping them gives the same result. (A gear outline has one fitted
    // spline per tooth gap, hundreds of samples each: all those pairs used to be tested.)
    let (ba, bb) = (sa.bbox, sb.bbox);
    let pad = 1e-7 * (1.0 + ba.iter().chain(bb.iter()).fold(0.0f64, |m, x| m.max(x.abs())));
    if ba[0] > bb[2] + pad || bb[0] > ba[2] + pad || ba[1] > bb[3] + pad || bb[1] > ba[3] + pad {
        return;
    }
    let (sa, sb) = (&sa.pts, &sb.pts);
    for i in 0..sa.len() - 1 {
        for j in 0..sb.len() - 1 {
            let (p0, p1) = (sa[i].1, sa[i + 1].1);
            let (q0, q1) = (sb[j].1, sb[j + 1].1);
            let d = sub(p1, p0);
            let e = sub(q1, q0);
            let den = cross(d, e);
            if den.abs() < 1e-300 {
                continue;
            }
            let w = sub(q0, p0);
            let u = cross(w, e) / den;
            let v = cross(w, d) / den;
            if !(-1e-9..=1.0 + 1e-9).contains(&u) || !(-1e-9..=1.0 + 1e-9).contains(&v) {
                continue;
            }
            let mut s = sa[i].0 + (sa[i + 1].0 - sa[i].0) * u;
            let mut t = sb[j].0 + (sb[j + 1].0 - sb[j].0) * v;
            for _ in 0..20 {
                let f = sub(a.geom.eval(s), b.geom.eval(t));
                let da = a.geom.d1(s);
                let db = b.geom.d1(t);
                // [da, -db] [ds dt]^T = -f
                let det = cross(da, [-db[0], -db[1]]);
                if det.abs() < 1e-300 {
                    break;
                }
                let ds = cross([-f[0], -f[1]], [-db[0], -db[1]]) / det;
                let dt = cross(da, [-f[0], -f[1]]) / det;
                s += ds;
                t += dt;
                if ds.abs() + dt.abs() < 1e-14 {
                    break;
                }
            }
            let clamp = |c: &Curve, x: f64| x.max(c.t0.min(c.t1)).min(c.t0.max(c.t1));
            let (s, t) = (clamp(a, s), clamp(b, t));
            if dist(a.geom.eval(s), b.geom.eval(t)) < 1e-6 {
                ta.push(s);
                tb.push(t);
            }
        }
    }
}

/// `[xmin, ymin, xmax, ymax]` of a line or circular arc, padded by 5e-3 + 1e-6 of its
/// size (the line/circle tangency tolerance reaches ~1e-3 for tiny radii);
/// None for other geometry (always tested).
fn curve_box(c: &Curve) -> Option<[f64; 4]> {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    let mut add = |q: P| {
        b[0] = b[0].min(q[0]);
        b[1] = b[1].min(q[1]);
        b[2] = b[2].max(q[0]);
        b[3] = b[3].max(q[1]);
    };
    match &c.geom {
        Geom::Line { .. } => {
            add(c.geom.eval(c.t0));
            add(c.geom.eval(c.t1));
        }
        Geom::Circle { .. } => {
            add(c.geom.eval(c.t0));
            add(c.geom.eval(c.t1));
            let (lo, hi) = (c.t0.min(c.t1), c.t0.max(c.t1));
            if !(hi - lo).is_finite() || hi - lo > 8.0 * PI {
                return None;
            }
            let k0 = (lo / (0.5 * PI)).floor() as i64 - 1;
            let k1 = (hi / (0.5 * PI)).ceil() as i64 + 1;
            for k in k0..=k1 {
                let t = k as f64 * 0.5 * PI;
                if t >= lo && t <= hi {
                    add(c.geom.eval(t));
                }
            }
        }
        _ => return None,
    }
    if !b.iter().all(|x| x.is_finite()) {
        return None;
    }
    let pad = 5e-3 + 1e-6 * b.iter().fold(0.0f64, |m, x| m.max(x.abs()));
    Some([b[0] - pad, b[1] - pad, b[2] + pad, b[3] + pad])
}

fn intersect(a: &Curve, b: &Curve, ca: &std::cell::OnceCell<Sampled>, cb: &std::cell::OnceCell<Sampled>, ta: &mut Vec<f64>, tb: &mut Vec<f64>) {
    match (&a.geom, &b.geom) {
        (Geom::Line { .. }, Geom::Line { .. }) => inter_line_line(a, b, ta, tb),
        (Geom::Line { .. }, Geom::Circle { .. }) => inter_line_circle(a, b, ta, tb),
        (Geom::Circle { .. }, Geom::Line { .. }) => inter_line_circle(b, a, tb, ta),
        (Geom::Circle { .. }, Geom::Circle { .. }) => inter_circle_circle(a, b, ta, tb),
        _ => inter_generic(a, b, ca.get_or_init(|| sampled(a)), cb.get_or_init(|| sampled(b)), ta, tb),
    }
}


// ---------------------------------------------------------------------------
// T-junctions

/// An end point lying on the inside of another curve (no shared vertex) within this distance (mm)
/// cuts that curve there; same tolerance as the kit's `splitAtJunctions`.
const T_TOL: f64 = 1e-4;

fn scale_hint(curves: &[Curve]) -> f64 {
    curves.iter().fold(1.0f64, |m, c| {
        let (p, q) = (c.geom.eval(c.t0), c.geom.eval(c.t1));
        m.max(p[0].abs()).max(p[1].abs()).max(q[0].abs()).max(q[1].abs())
    })
}

/// Newton on `Pj(a) = Pi(b)` from (`e`, `t`): the point where curve `j` (carried past its end `e`) meets
/// curve `i` near `q`. `None` when it does not converge within `T_TOL` of `q` or leaves `i`.
fn meet(cj: &Curve, e: f64, ci: &Curve, t: f64, q: P) -> Option<(f64, f64)> {
    let (mut a, mut b) = (e, t);
    let mut ok = false;
    for _ in 0..40 {
        let (pa, pb) = (cj.geom.eval(a), ci.geom.eval(b));
        let f = sub(pa, pb);
        if f[0].hypot(f[1]) <= 1e-13 * (1.0 + pa[0].abs().max(pa[1].abs())) {
            ok = true;
            break;
        }
        let (da, db) = (cj.geom.d1(a), ci.geom.d1(b));
        // [da, -db] * [x, y] = -f
        let det = -da[0] * db[1] + db[0] * da[1];
        if det.abs() <= 1e-9 * da[0].hypot(da[1]) * db[0].hypot(db[1]) {
            return None;
        }
        let x = (f[0] * db[1] - db[0] * f[1]) / det;
        let y = (f[0] * da[1] - da[0] * f[1]) / det;
        a += x;
        b += y;
        if !a.is_finite() || !b.is_finite() {
            return None;
        }
    }
    if !ok || dist(cj.geom.eval(a), q) > T_TOL {
        return None;
    }
    // keep the meeting point on `i` (a circle wraps)
    let b = match &ci.geom {
        Geom::Circle { .. } | Geom::Ellipse { .. } => {
            if ci.closed {
                ci.t0 + (b - ci.t0).rem_euclid(2.0 * PI)
            } else {
                arc_param(ci, b)?
            }
        }
        _ if ci.closed && (b < ci.t0 || b > ci.t1) => return None,
        _ => b,
    };
    let p = ci.geom.eval(b);
    let on = b > ci.t0.min(ci.t1) && b < ci.t0.max(ci.t1) || ci.closed;
    let near_end = !ci.closed && (dist(p, ci.geom.eval(ci.t0)) <= T_TOL || dist(p, ci.geom.eval(ci.t1)) <= T_TOL);
    if !on || near_end || dist(p, cj.geom.eval(a)) > 1e-9 * (1.0 + p[0].abs().max(p[1].abs())) {
        return None;
    }
    Some((a, b))
}

/// Parameter on `c` (strictly inside its range, off both ends by more than `T_TOL`) of the point nearest `q`
/// when that point is within `T_TOL` of `q`.
fn param_near(c: &Curve, q: P, dir: P) -> Option<f64> {
    let t = match &c.geom {
        Geom::Line { p, d } => {
            let dd = dot(*d, *d);
            if dd <= 0.0 {
                return None;
            }
            ((dot(sub(q, *p), *d)) / dd).clamp(0.0, 1.0)
        }
        Geom::Circle { c: cc, r } => {
            if ((q[0] - cc[0]).hypot(q[1] - cc[1]) - r).abs() > T_TOL {
                return None;
            }
            arc_param(c, (q[1] - cc[1]).atan2(q[0] - cc[0]))?
        }
        _ => {
            let s = samples(c);
            let (k, _) = s.iter().enumerate().min_by(|a, b| dist(a.1 .1, q).total_cmp(&dist(b.1 .1, q)))?;
            let (mut lo, mut hi) = (s[k.saturating_sub(1)].0, s[(k + 1).min(s.len() - 1)].0);
            for _ in 0..60 {
                let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                if dist(c.geom.eval(m1), q) < dist(c.geom.eval(m2), q) {
                    hi = m2;
                } else {
                    lo = m1;
                }
            }
            (lo + hi) / 2.0
        }
    };
    let p = c.geom.eval(t);
    if !t.is_finite() || !(dist(p, q) <= T_TOL) {
        return None;
    }
    let near_end = !c.closed && (dist(p, c.geom.eval(c.t0)) <= T_TOL || dist(p, c.geom.eval(c.t1)) <= T_TOL);
    // a curve running along this one (a collinear overlap, a tangent arc) is no T-junction
    let (u, w) = (c.geom.d1(t), dir);
    let (lu, lw) = (u[0].hypot(u[1]), w[0].hypot(w[1]));
    if near_end || !(lu > 0.0 && lw > 0.0) || cross(u, w).abs() <= 1e-3 * lu * lw {
        return None;
    }
    Some(t)
}

// ---------------------------------------------------------------------------
// arrangement

#[derive(Debug, Clone)]
struct Piece {
    curve: usize,
    t0: f64,
    t1: f64,
    v0: usize,
    v1: usize,
    alive: bool,
}

struct Graph {
    verts: Vec<P>,
    tol: f64,
    grid: std::collections::HashMap<(i64, i64), Vec<usize>>,
}

impl Graph {
    fn new(tol: f64) -> Self {
        Self { verts: Vec::new(), tol, grid: std::collections::HashMap::new() }
    }

    fn vertex(&mut self, p: P) -> usize {
        let tol = self.tol;
        if p[0].is_finite() && p[1].is_finite() && tol > 0.0 {
            let inv = 1.0 / tol;
            let gx = (p[0] * inv).floor();
            let gy = (p[1] * inv).floor();
            if gx.abs() < 1e15 && gy.abs() < 1e15 {
                let (cx, cy) = (gx as i64, gy as i64);
                let mut best: Option<usize> = None;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        if let Some(bucket) = self.grid.get(&(cx + dx, cy + dy)) {
                            for &i in bucket {
                                if best.is_none_or(|b| i < b) && near(self.verts[i], p, tol) {
                                    best = Some(i);
                                }
                            }
                        }
                    }
                }
                if let Some(i) = best {
                    return i;
                }
                let id = self.verts.len();
                self.verts.push(p);
                self.grid.entry((cx, cy)).or_default().push(id);
                return id;
            }
        }
        for (i, v) in self.verts.iter().enumerate() {
            if near(*v, p, tol) {
                return i;
            }
        }
        self.verts.push(p);
        self.verts.len() - 1
    }
}

struct Bvh2Node {
    bb: [f64; 4],
    left: usize,
    right: usize,
    // When `right == usize::MAX`, `left` is the face index.
}

struct Bvh2 {
    nodes: Vec<Bvh2Node>,
}

impl Bvh2 {
    fn build(boxes: &[[f64; 4]]) -> Self {
        let mut nodes = Vec::with_capacity(boxes.len().saturating_mul(2));
        if !boxes.is_empty() {
            let mut order: Vec<usize> = (0..boxes.len()).collect();
            Self::build_rec(boxes, &mut order, &mut nodes);
        }
        Self { nodes }
    }

    fn build_rec(boxes: &[[f64; 4]], idx: &mut [usize], nodes: &mut Vec<Bvh2Node>) -> usize {
        if idx.len() == 1 {
            let i = idx[0];
            let id = nodes.len();
            nodes.push(Bvh2Node { bb: boxes[i], left: i, right: usize::MAX });
            return id;
        }
        let mut bb = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for &i in idx.iter() {
            let b = boxes[i];
            bb[0] = bb[0].min(b[0]);
            bb[1] = bb[1].min(b[1]);
            bb[2] = bb[2].max(b[2]);
            bb[3] = bb[3].max(b[3]);
        }
        let axis = if (bb[2] - bb[0]) >= (bb[3] - bb[1]) { 0 } else { 1 };
        let mid = idx.len() / 2;
        idx.select_nth_unstable_by(mid, |&a, &b| {
            let ca = boxes[a][axis] + boxes[a][axis + 2];
            let cb = boxes[b][axis] + boxes[b][axis + 2];
            ca.total_cmp(&cb)
        });
        let (l_slice, r_slice) = idx.split_at_mut(mid);
        let id = nodes.len();
        nodes.push(Bvh2Node { bb, left: 0, right: 0 });
        let left = Self::build_rec(boxes, l_slice, nodes);
        let right = Self::build_rec(boxes, r_slice, nodes);
        nodes[id].left = left;
        nodes[id].right = right;
        id
    }

    fn query_point(&self, pt: P, out: &mut Vec<usize>) {
        out.clear();
        if self.nodes.is_empty() {
            return;
        }
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;
        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if pt[0] < node.bb[0] || pt[0] > node.bb[2] || pt[1] < node.bb[1] || pt[1] > node.bb[3] {
                continue;
            }
            if node.right == usize::MAX {
                out.push(node.left);
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left;
                stack[sp + 1] = node.right;
                sp += 2;
            } else {
                // fallback for very deep trees
                let mut v = vec![node.left, node.right];
                while let Some(ni) = v.pop() {
                    let nd = &self.nodes[ni];
                    if pt[0] < nd.bb[0] || pt[0] > nd.bb[2] || pt[1] < nd.bb[1] || pt[1] > nd.bb[3] {
                        continue;
                    }
                    if nd.right == usize::MAX {
                        out.push(nd.left);
                    } else {
                        v.push(nd.left);
                        v.push(nd.right);
                    }
                }
            }
        }
    }
}

fn dedup_sorted(v: &mut Vec<f64>, tol: f64) {
    v.sort_by(|a, b| a.total_cmp(b));
    let mut out: Vec<f64> = Vec::new();
    for x in v.iter() {
        if out.last().is_none_or(|l| (x - l).abs() > tol) {
            out.push(*x);
        }
    }
    *v = out;
}

/// Of the cuts `ts` (sorted) of a curve that is no line, those next to each other on one vertex become one; an end of an open
/// curve stays. A stub between them would be a loop on that vertex, and a curve that lost it would not reach its own end.
fn merge_close(c: &Curve, ts: &mut Vec<f64>, g: &mut Graph) {
    if matches!(c.geom, Geom::Line { .. }) {
        return;
    }
    // (the vertices tell, not the distance: the curves that cross here end on them)
    let mut short = |a: f64, b: f64| {
        let (p, q) = (c.geom.eval(a), c.geom.eval(b));
        let small = (b - a).abs() < 0.25 * (c.t1 - c.t0).abs() && dist(p, q) <= 2.0 * g.tol && dist(p, c.geom.eval((a + b) / 2.0)) <= 2.0 * g.tol;
        small && g.vertex(p) == g.vertex(q)
    };
    let mut k = 0;
    while k + 1 < ts.len() {
        if !short(ts[k], ts[k + 1]) {
            k += 1;
        } else if c.closed || k + 2 < ts.len() {
            ts.remove(k + 1);
        } else if k > 0 {
            ts.remove(k);
            k -= 1;
        } else {
            break;
        }
    }
    if c.closed && ts.len() > 1 && short(ts[ts.len() - 1], ts[0] + (c.t1 - c.t0)) {
        ts.pop();
    }
}

/// About as thin as what a solid cannot tell apart (1e-6 mm): what is left between two lines that nearly coincide.
fn thin(poly: &[P]) -> bool {
    let round: f64 = (0..poly.len()).map(|i| dist(poly[i], poly[(i + 1) % poly.len()])).sum();
    area(poly) < 0.5 * round * 2e-6
}

/// Half-edge `h`: piece `h/2`, forward if even.
fn he_start_param(pcs: &[Piece], h: usize) -> f64 {
    let p = &pcs[h / 2];
    if h.is_multiple_of(2) {
        p.t0
    } else {
        p.t1
    }
}
fn he_end_param(pcs: &[Piece], h: usize) -> f64 {
    let p = &pcs[h / 2];
    if h.is_multiple_of(2) {
        p.t1
    } else {
        p.t0
    }
}
fn he_from(pcs: &[Piece], h: usize) -> usize {
    if h.is_multiple_of(2) {
        pcs[h / 2].v0
    } else {
        pcs[h / 2].v1
    }
}
fn he_to(pcs: &[Piece], h: usize) -> usize {
    if h.is_multiple_of(2) {
        pcs[h / 2].v1
    } else {
        pcs[h / 2].v0
    }
}

/// Outgoing direction angle and signed curvature of a half-edge at its start.
fn he_dir(curves: &[Curve], pcs: &[Piece], h: usize) -> (f64, f64) {
    let p = &pcs[h / 2];
    let g = &curves[p.curve].geom;
    let t = he_start_param(pcs, h);
    let mut d = g.d1(t);
    let dd = g.d2(t);
    let sgn = if (p.t1 - p.t0) >= 0.0 { 1.0 } else { -1.0 };
    let fwd = h.is_multiple_of(2);
    let s = if fwd { sgn } else { -sgn };
    d = [d[0] * s, d[1] * s];
    let sp = d[0].hypot(d[1]);
    // curvature of the traversed curve (left positive); second derivative is
    // unchanged by parameter reversal, first derivative flips.
    let k = if sp > 1e-300 { cross(d, dd) / (sp * sp * sp) } else { 0.0 };
    (d[1].atan2(d[0]), k)
}

/// Pieces that leave a vertex (`out`, sorted) in nearly one direction but from points a hair apart: which of them lies to the
/// left is told by where they are half way along the shortest, since they do not cross before their next cut.
fn side_by_side(curves: &[Curve], pcs: &[Piece], out: &mut [(f64, f64, usize)]) {
    let from = |h: usize| curves[pcs[h / 2].curve].geom.eval(he_start_param(pcs, h));
    if out.len() < 3 || out.iter().all(|x| dist(from(x.2), from(out[0].2)) <= 1e-11) {
        return;
    }
    // (round the circle from its widest gap, so that no group is cut in two)
    let gap = |k: usize| if k == 0 { out[0].0 + 2.0 * PI - out[out.len() - 1].0 } else { out[k].0 - out[k - 1].0 };
    let first = (0..out.len()).max_by(|&a, &b| gap(a).total_cmp(&gap(b))).unwrap_or(0);
    out[..first].iter_mut().for_each(|x| x.0 += 2.0 * PI);
    out.rotate_left(first);
    let mut i = 0;
    while i < out.len() {
        let n = 1 + out[i..].windows(2).take_while(|w| w[1].0 - w[0].0 < 0.1).count();
        let g = &mut out[i..i + n];
        i += n;
        let p = from(g[0].2);
        if n < 2 {
            continue;
        }
        let long = |h: usize| {
            let q = &pcs[h / 2];
            let c = &curves[q.curve].geom;
            dist(c.eval(q.t0), c.eval((q.t0 + q.t1) / 2.0))
        };
        let half = g.iter().map(|x| long(x.2)).fold(f64::MAX, f64::min);
        let (sin, cos) = g[0].0.sin_cos();
        let left = |h: usize| {
            let q = &pcs[h / 2];
            let (c, t) = (&curves[q.curve].geom, he_start_param(pcs, h));
            let d = c.d1(t);
            let to = if (t == q.t0) == (q.t1 >= q.t0) { 1.0 } else { -1.0 };
            cross([cos, sin], sub(c.eval(t + to * half / d[0].hypot(d[1]).max(1e-300)), p))
        };
        let mut by: Vec<(f64, (f64, f64, usize))> = g.iter().map(|x| (left(x.2), *x)).collect();
        by.sort_by(|a, b| a.0.total_cmp(&b.0));
        g.iter_mut().zip(by).for_each(|(x, b)| *x = b.1);
    }
}

fn loop_polygon(curves: &[Curve], pcs: &[Piece], cyc: &[usize]) -> Vec<P> {
    let mut poly = Vec::new();
    for &h in cyc {
        let c = &curves[pcs[h / 2].curve];
        let (ta, tb) = (he_start_param(pcs, h), he_end_param(pcs, h));
        let n = match &c.geom {
            Geom::Line { .. } => 1,
            Geom::Circle { .. } | Geom::Ellipse { .. } => (((tb - ta).abs() / (PI / 64.0)).ceil() as usize).max(2),
            _ => 48,
        };
        for i in 0..n {
            poly.push(c.geom.eval(ta + (tb - ta) * i as f64 / n as f64));
        }
    }
    poly
}

fn area(poly: &[P]) -> f64 {
    let mut a = 0.0;
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        a += cross(p, q);
    }
    a / 2.0
}

fn inside(poly: &[P], q: P) -> bool {
    let mut c = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + n - 1) % n]);
        if (a[1] > q[1]) != (b[1] > q[1]) {
            let x = (b[0] - a[0]) * (q[1] - a[1]) / (b[1] - a[1]) + a[0];
            if q[0] < x {
                c = !c;
            }
        }
    }
    c
}

fn seg_of(curves: &[Curve], pcs: &[Piece], h: usize) -> Seg {
    let c = &curves[pcs[h / 2].curve];
    let (ta, tb) = (he_start_param(pcs, h), he_end_param(pcs, h));
    Seg {
        kind: c.kind,
        tag: c.tag.clone(),
        a: c.geom.eval(ta),
        b: c.geom.eval(tb),
        curve: SegGeom { geom: c.geom.clone(), ta, tb },
    }
}

/// Compute the closed profiles of a sketch.
pub fn profiles(sk: &Sketch) -> Profiles {
    profiles_with(sk, &super::text::layout_all(sk))
}

/// [`profiles`] with the text entities already laid out (their regions follow the arrangement's).
pub fn profiles_with(sk: &Sketch, texts: &[super::text::TextLayout]) -> Profiles {
    let (curves, any) = curves_of(sk);
    let n = curves.len();
    let split_overlaps = matches!(sk.raw.get("splitOverlaps"), Some(Json::Bool(true)));
    // split parameters
    let mut params: Vec<Vec<f64>> = curves.iter().map(|c| vec![c.t0, c.t1]).collect();
    // conservative boxes (padded past every intersection tolerance below):
    // curves with disjoint boxes cannot cross
    let boxes: Vec<Option<[f64; 4]>> = curves.iter().map(curve_box).collect();
    let sampled_of: Vec<std::cell::OnceCell<Sampled>> = (0..n).map(|_| std::cell::OnceCell::new()).collect();
    let mut do_pair = |i: usize, j: usize| {
        let (i, j) = if i < j { (i, j) } else { (j, i) };
        let (mut ta, mut tb) = (Vec::new(), Vec::new());
        intersect(&curves[i], &curves[j], &sampled_of[i], &sampled_of[j], &mut ta, &mut tb);
        if split_overlaps {
            overlap_line_line(&curves[i], &curves[j], &mut ta, &mut tb);
        }
        params[i].extend(ta);
        params[j].extend(tb);
    };
    if n <= 64 {
        for i in 0..n {
            for j in i + 1..n {
                if let (Some(a), Some(b)) = (&boxes[i], &boxes[j]) {
                    if a[0] > b[2] || b[0] > a[2] || a[1] > b[3] || b[1] > a[3] {
                        continue;
                    }
                }
                do_pair(i, j);
            }
        }
    } else {
        // Sweep-and-prune on X for bounded curves; unbounded curves tested against all others.
        let mut bounded: Vec<(usize, [f64; 4])> = Vec::with_capacity(n);
        let mut unbounded: Vec<usize> = Vec::new();
        for i in 0..n {
            if let Some(b) = boxes[i] {
                bounded.push((i, b));
            } else {
                unbounded.push(i);
            }
        }
        bounded.sort_unstable_by(|a, b| a.1[0].total_cmp(&b.1[0]));
        for ii in 0..bounded.len() {
            let (i, a) = bounded[ii];
            for jj in ii + 1..bounded.len() {
                let (j, b) = bounded[jj];
                if b[0] > a[2] {
                    break;
                }
                if a[1] > b[3] || b[1] > a[3] {
                    continue;
                }
                do_pair(i, j);
            }
        }
        for (ui, &u) in unbounded.iter().enumerate() {
            for &(j, _) in &bounded {
                do_pair(u, j);
            }
            for &v in &unbounded[ui + 1..] {
                do_pair(u, v);
            }
        }
    }
    // T-junctions: an open curve's free end point on another curve's inside, with no shared vertex, is
    // moved along its own curve to meet that curve exactly (a gap of less than `T_TOL`), and the curve it
    // meets is cut there
    let ends: Vec<(usize, P)> = curves.iter().enumerate().filter(|(_, c)| !c.closed).flat_map(|(k, c)| [(k, c.geom.eval(c.t0)), (k, c.geom.eval(c.t1))]).collect();
    // joint tolerance, once: scale_hint walks every curve, and calling it per end pair made this cubic
    let joint_tol = 1e-7 * scale_hint(&curves);
    for j in 0..n {
        if curves[j].closed {
            continue;
        }
        for which in 0..2 {
            let e = if which == 0 { curves[j].t0 } else { curves[j].t1 };
            let q = curves[j].geom.eval(e);
            if !q[0].is_finite() || !q[1].is_finite() {
                continue;
            }
            // another curve ending here: a joint, not a free end
            if ends.iter().any(|(k, p)| *k != j && near(*p, q, joint_tol)) {
                continue;
            }
            for i in 0..n {
                if i == j {
                    continue;
                }
                if let Some(b) = &boxes[i] {
                    if q[0] < b[0] - T_TOL || q[0] > b[2] + T_TOL || q[1] < b[1] - T_TOL || q[1] > b[3] + T_TOL {
                        continue;
                    }
                }
                // an existing cut (a crossing, a shared end) already serves this end point
                if params[i].iter().any(|&t| near(curves[i].geom.eval(t), q, T_TOL)) {
                    continue;
                }
                let dj = curves[j].geom.d1(e);
                let Some(t) = param_near(&curves[i], q, dj) else { continue };
                let Some((a2, b2)) = meet(&curves[j], e, &curves[i], t, q) else { continue };
                if let Some(slot) = params[j].iter_mut().find(|x| **x == e) {
                    *slot = a2;
                }
                params[i].push(b2);
                break;
            }
        }
    }
    // pieces
    let mut scale = 1.0f64;
    for c in &curves {
        for t in [c.t0, c.t1] {
            let p = c.geom.eval(t);
            scale = scale.max(p[0].abs()).max(p[1].abs());
        }
    }
    let exact_tol = 1e-9 * scale.max(1.0) * 10.0;
    let mut g = Graph::new(exact_tol.max(CLOSE_GAP));
    let mut pcs: Vec<Piece> = Vec::new();
    let mut pcs_by_verts: std::collections::HashMap<(usize, usize), Vec<usize>> = std::collections::HashMap::new();
    for (ci, c) in curves.iter().enumerate() {
        let mut ts = params[ci].clone();
        dedup_sorted(&mut ts, EPS_T * (c.t1 - c.t0).abs().max(1.0));
        if !c.closed {
            merge_close(c, &mut ts, &mut g);
        }
        let mut cuts: Vec<(f64, f64)> = Vec::new();
        if c.closed {
            // interior split params (excluding the seam unless it's a real cut)
            let span = c.t1 - c.t0;
            let mut inner: Vec<f64> = ts
                .iter()
                .copied()
                .filter(|t| (t - c.t0).abs() > EPS_T * span && (t - c.t1).abs() > EPS_T * span)
                .collect();
            let seam_cut = params[ci].iter().filter(|t| (*t - c.t0).abs() <= EPS_T * span || (*t - c.t1).abs() <= EPS_T * span).count() > 2;
            if seam_cut {
                inner.insert(0, c.t0);
            }
            merge_close(c, &mut inner, &mut g);
            if inner.is_empty() {
                if let Geom::Spline(_) | Geom::BSpline { .. } = c.geom {
                    // oracle: closed splines are split at half length
                    let m = c.t0 + span / 2.0;
                    cuts.push((c.t0, m));
                    cuts.push((m, c.t1));
                } else {
                    cuts.push((c.t0, c.t1));
                }
            } else {
                for k in 0..inner.len() {
                    let a = inner[k];
                    let b = if k + 1 < inner.len() { inner[k + 1] } else { inner[0] + span };
                    cuts.push((a, b));
                }
            }
        } else {
            for k in 0..ts.len() - 1 {
                cuts.push((ts[k], ts[k + 1]));
            }
        }
        for (a, b) in cuts {
            if (b - a).abs() <= EPS_T * (c.t1 - c.t0).abs().max(1e-300) {
                continue;
            }
            let pa = c.geom.eval(a);
            let pb = c.geom.eval(b);
            let v0 = g.vertex(pa);
            let v1 = g.vertex(pb);
            let mid = c.geom.eval((a + b) / 2.0);
            // a piece too short to be told from its own vertex (the stub a line keeps past a crossing when its end
            // overshoots the line it was meant to end on by less than the vertex tolerance) is no edge: kept, it is a
            // loop on one vertex that no pruning removes and that breaks the faces next to it
            // (a closed circle, ellipse or spline is also one vertex to itself, and its own size can sit under ten vertex
            // tolerances far from the origin, where the tolerance scales with the coordinates: only a small part of such a
            // curve is a stub, as the one an arc keeps when another curve crosses it next to the joint where it ends)
            let part = matches!(c.geom, Geom::Line { .. }) || (b - a).abs() < 0.25 * (c.t1 - c.t0).abs();
            if part && v0 == v1 && dist(mid, pa) <= g.tol * 10.0 && dist(pa, pb) <= g.tol {
                continue;
            }
            // drop exact duplicates of an earlier piece
            let vkey = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
            let dup = pcs_by_verts.get(&vkey).is_some_and(|list| {
                list.iter().any(|&qi| {
                    let q = &pcs[qi];
                    let qc = &curves[q.curve];
                    near(qc.geom.eval((q.t0 + q.t1) / 2.0), mid, g.tol * 10.0)
                })
            });
            if dup {
                continue;
            }
            let pid = pcs.len();
            pcs.push(Piece { curve: ci, t0: a, t1: b, v0, v1, alive: true });
            pcs_by_verts.entry(vkey).or_default().push(pid);
        }
    }
    // prune dangling pieces
    loop {
        let mut deg = vec![0usize; g.verts.len()];
        for p in pcs.iter().filter(|p| p.alive) {
            deg[p.v0] += 1;
            deg[p.v1] += 1;
        }
        let mut changed = false;
        for p in pcs.iter_mut().filter(|p| p.alive) {
            if deg[p.v0] < 2 || deg[p.v1] < 2 {
                p.alive = false;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    let nh = pcs.len() * 2;
    // outgoing half-edges per vertex, sorted CCW by (angle, curvature)
    let mut out: Vec<Vec<(f64, f64, usize)>> = vec![Vec::new(); g.verts.len()];
    for h in 0..nh {
        if !pcs[h / 2].alive {
            continue;
        }
        let (a, k) = he_dir(&curves, &pcs, h);
        out[he_from(&pcs, h)].push((a, k, h));
    }
    for o in out.iter_mut() {
        o.sort_by(|x, y| {
            if (x.0 - y.0).abs() < 1e-9 {
                x.1.total_cmp(&y.1)
            } else {
                x.0.total_cmp(&y.0)
            }
        });
        side_by_side(&curves, &pcs, o);
    }
    let next = |h: usize| -> usize {
        let v = he_to(&pcs, h);
        let t = h ^ 1;
        let o = &out[v];
        let i = o.iter().position(|e| e.2 == t).unwrap();
        o[(i + o.len() - 1) % o.len()].2
    };
    // trace cycles
    let mut seen = vec![false; nh];
    let mut faces: Vec<Vec<usize>> = Vec::new();
    let mut exteriors: Vec<Vec<usize>> = Vec::new();
    for h0 in 0..nh {
        if seen[h0] || !pcs[h0 / 2].alive {
            continue;
        }
        let mut cyc = Vec::new();
        let mut h = h0;
        while !seen[h] {
            seen[h] = true;
            cyc.push(h);
            h = next(h);
        }
        let poly = loop_polygon(&curves, &pcs, &cyc);
        if area(&poly) > 0.0 {
            faces.push(cyc);
        } else {
            exteriors.push(cyc);
        }
    }
    // components (union-find over vertices)
    let mut uf: Vec<usize> = (0..g.verts.len()).collect();
    fn find(uf: &mut Vec<usize>, x: usize) -> usize {
        let mut x = x;
        while uf[x] != x {
            uf[x] = uf[uf[x]];
            x = uf[x];
        }
        x
    }
    for p in pcs.iter().filter(|p| p.alive) {
        let (a, b) = (find(&mut uf, p.v0), find(&mut uf, p.v1));
        uf[a] = b;
    }
    let comp_of = |uf: &mut Vec<usize>, cyc: &Vec<usize>| find(uf, pcs[cyc[0] / 2].v0);
    let face_comp: Vec<usize> = faces.iter().map(|f| comp_of(&mut uf, f)).collect();
    let face_poly: Vec<Vec<P>> = faces.iter().map(|f| loop_polygon(&curves, &pcs, f)).collect();
    let face_box: Vec<[f64; 4]> = face_poly
        .iter()
        .map(|poly| {
            let mut bb = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
            for &p in poly {
                bb[0] = bb[0].min(p[0]);
                bb[1] = bb[1].min(p[1]);
                bb[2] = bb[2].max(p[0]);
                bb[3] = bb[3].max(p[1]);
            }
            bb
        })
        .collect();
    let face_bvh = Bvh2::build(&face_box);
    // a probe point on each face boundary (components are disjoint, so any
    // boundary point of F is inside/outside another component's face as a whole)
    let probe = |cyc: &Vec<usize>| -> P {
        let h = cyc[0];
        let c = &curves[pcs[h / 2].curve];
        c.geom.eval((he_start_param(&pcs, h) + he_end_param(&pcs, h)) / 2.0)
    };
    let mut cand_buf: Vec<usize> = Vec::new();
    let mut containers = |pt: P, comp: usize| -> Vec<usize> {
        face_bvh.query_point(pt, &mut cand_buf);
        let mut out: Vec<usize> = cand_buf.iter().copied().filter(|&j| face_comp[j] != comp && inside(&face_poly[j], pt)).collect();
        out.sort_unstable();
        out
    };
    let depth: Vec<usize> = (0..faces.len()).map(|i| containers(probe(&faces[i]), face_comp[i]).len()).collect();
    // holes: exterior cycles whose innermost container is the face
    let mut holes_of: Vec<Vec<(usize, Vec<usize>)>> = vec![Vec::new(); faces.len()];
    for ext in &exteriors {
        let comp = comp_of(&mut uf, ext);
        let cs = containers(probe(ext), comp);
        if let Some(&inner) = cs.iter().max_by_key(|&&j| depth[j]) {
            // CCW outline = reverse of twins; rotate to min index; hole = reverse again
            let mut ccw: Vec<usize> = ext.iter().rev().map(|h| h ^ 1).collect();
            let k = (0..ccw.len()).min_by_key(|&i| ccw[i]).unwrap();
            ccw.rotate_left(k);
            let hole: Vec<usize> = ccw.iter().rev().map(|h| h ^ 1).collect();
            let key = *ccw.iter().min().unwrap();
            holes_of[inner].push((key, hole));
        }
    }
    let at = joints(&curves, &pcs, g.verts.len(), exact_tol);
    let segs_of = |hs: &[usize]| -> Vec<Seg> {
        hs.iter()
            .map(|&h| {
                let mut s = seg_of(&curves, &pcs, h);
                let (a, b) = (at[he_from(&pcs, h)], at[he_to(&pcs, h)]);
                match s.curve.geom {
                    Geom::Line { .. } => {
                        a.into_iter().for_each(|p| move_line_end(&mut s, false, p));
                        b.into_iter().for_each(|p| move_line_end(&mut s, true, p));
                    }
                    Geom::Circle { .. } if a.or(b).is_some() && he_from(&pcs, h) != he_to(&pcs, h) => {
                        let (a, b) = (a.unwrap_or(s.a), b.unwrap_or(s.b));
                        move_arc_ends(&mut s, a, b);
                    }
                    _ => {}
                }
                s
            })
            .collect()
    };
    // (a sketch of nothing else keeps them: what is made of it says what is wrong)
    let drop_thin = (0..faces.len()).any(|i| depth[i] % 2 == 0 && !thin(&face_poly[i]));
    let mut regions: Vec<(usize, Region)> = Vec::new();
    for (i, f) in faces.iter().enumerate() {
        if depth[i] % 2 == 1 || drop_thin && thin(&face_poly[i]) {
            continue;
        }
        let mut cyc = f.clone();
        let k = (0..cyc.len()).min_by_key(|&j| cyc[j]).unwrap();
        cyc.rotate_left(k);
        let mut hs = holes_of[i].clone();
        hs.sort_by_key(|h| h.0);
        regions.push((
            cyc[0],
            Region {
                outer: segs_of(&cyc),
                holes: hs.iter().map(|(_, h)| segs_of(h)).collect(),
            },
        ));
    }
    regions.sort_by_key(|r| r.0);
    let mut regions: Vec<Region> = regions.into_iter().map(|r| r.1).collect();
    let mut comp_counts: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
    for &c in &face_comp {
        *comp_counts.entry(c).or_insert(0) += 1;
    }
    let mut fills: Vec<(usize, Region)> = Vec::new();
    for (i, f) in faces.iter().enumerate() {
        if depth[i].is_multiple_of(2) || comp_counts.get(&face_comp[i]).copied().unwrap_or(0) < 2 {
            continue;
        }
        let mut cyc = f.clone();
        let k = (0..cyc.len()).min_by_key(|&j| cyc[j]).unwrap();
        cyc.rotate_left(k);
        let mut hs = holes_of[i].clone();
        hs.sort_by_key(|h| h.0);
        fills.push((
            cyc[0],
            Region {
                outer: segs_of(&cyc),
                holes: hs.iter().map(|(_, h)| segs_of(h)).collect(),
            },
        ));
    }
    fills.sort_by_key(|r| r.0);
    let fills: Vec<Region> = fills.into_iter().map(|r| r.1).collect();
    // ends that met only through the closing gap (up to `CLOSE_GAP`) are moved together, so the loops are closed
    // curves for everything downstream; ends that already met exactly (within the old vertex tolerance) are left alone
    let snap_region = |r: &mut Region| {
        snap_loop(&mut r.outer, exact_tol);
        for h in r.holes.iter_mut() {
            snap_loop(h, exact_tol);
        }
    };
    regions.iter_mut().for_each(snap_region);
    let mut fills = fills;
    fills.iter_mut().for_each(snap_region);
    regions.extend(super::text::regions(texts));
    Profiles { open: regions.is_empty() && any, regions, fills }
}

/// The one point of every vertex whose pieces end more than `exact` apart: the end of its first curved piece, else the middle
/// of its ends. The regions around a vertex then share it (each closed by itself, two that touch there would miss each other
/// by the gap, and the solids made of them could not be joined).
fn joints(curves: &[Curve], pcs: &[Piece], verts: usize, exact: f64) -> Vec<Option<P>> {
    let mut ends: Vec<Vec<(bool, P)>> = vec![Vec::new(); verts];
    for p in pcs.iter().filter(|p| p.alive) {
        let c = &curves[p.curve];
        let line = matches!(c.geom, Geom::Line { .. });
        ends[p.v0].push((line, c.geom.eval(p.t0)));
        ends[p.v1].push((line, c.geom.eval(p.t1)));
    }
    ends.iter()
        .map(|e| {
            if e.iter().all(|x| dist(x.1, e[0].1) <= exact) {
                return None;
            }
            let sum = e.iter().fold([0.0; 2], |s, x| [s[0] + x.1[0], s[1] + x.1[1]]);
            let mid = [sum[0] / e.len() as f64, sum[1] / e.len() as f64];
            Some(e.iter().find(|x| !x.0).map_or(mid, |x| x.1))
        })
        .collect()
}

/// Largest gap between two curve ends (mm) that still counts as closed: the ends are snapped together.
pub const CLOSE_GAP: f64 = 1e-5;

/// Move the end of segment `i` and the start of the next onto one point when they are more than `exact` apart. A
/// line gives way to the other piece (its end is moved, the line re-drawn through the new end points); two curved
/// pieces keep their own ends (the gap stays under `CLOSE_GAP`).
fn snap_loop(l: &mut Vec<Seg>, exact: f64) {
    let n = l.len();
    if n < 2 {
        return;
    }
    let is_line = |s: &Seg| matches!(s.curve.geom, Geom::Line { .. });
    for i in 0..n {
        let j = (i + 1) % n;
        let (e, st) = (l[i].b, l[j].a);
        if dist(e, st) <= exact {
            continue;
        }
        let target = match (is_line(&l[i]), is_line(&l[j])) {
            (true, false) => st,
            (false, true) => e,
            (true, true) => [(e[0] + st[0]) / 2.0, (e[1] + st[1]) / 2.0],
            (false, false) => continue,
        };
        if is_line(&l[i]) {
            move_line_end(&mut l[i], true, target);
        }
        if is_line(&l[j]) {
            move_line_end(&mut l[j], false, target);
        }
    }
}

/// Re-draw a line segment with its end (`end`) or start moved to `to`.
fn move_line_end(s: &mut Seg, end: bool, to: P) {
    if end {
        s.b = to;
    } else {
        s.a = to;
    }
    s.curve = SegGeom { geom: Geom::Line { p: s.a, d: sub(s.b, s.a) }, ta: 0.0, tb: 1.0 };
}

/// Re-draw an arc through `a` and `b`, a hair from its own ends: the circle about the point nearest the old centre that is as
/// far from the one as from the other.
fn move_arc_ends(s: &mut Seg, a: P, b: P) {
    let Geom::Circle { c, .. } = s.curve.geom else { return };
    let d = sub(b, a);
    let dd = dot(d, d);
    if (a == s.a && b == s.b) || !(dd > 0.0) {
        return;
    }
    let off = dot(sub(c, [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0]), d) / dd;
    let c = [c[0] - off * d[0], c[1] - off * d[1]];
    let turn = |q: P, t: f64| {
        let x = (q[1] - c[1]).atan2(q[0] - c[0]);
        x + 2.0 * PI * ((t - x) / (2.0 * PI)).round()
    };
    s.curve = SegGeom { geom: Geom::Circle { c, r: dist(a, c) }, ta: turn(a, s.curve.ta), tb: turn(b, s.curve.tb) };
    (s.a, s.b) = (a, b);
}

/// The non-construction curves of `sk` as ONE open chain (surface-loft
/// profile): `None` unless they form a single simple path (no closed
/// curve, branch, cycle or second component). Oracle probes (surface
/// loft, 3-line chain in every entity order / direction): the chain runs
/// in the direction of the first-listed entity that has a free end - from
/// that free end when the entity starts there, from the other end of the
/// chain when it ends there. No intersections are split.
pub fn open_chain(sk: &Sketch) -> Option<Vec<Seg>> {
    let (curves, _) = curves_of(sk);
    if curves.is_empty() || curves.iter().any(|c| c.closed) {
        return None;
    }
    let ends: Vec<(P, P)> = curves.iter().map(|c| (c.geom.eval(c.t0), c.geom.eval(c.t1))).collect();
    let mut scale = 1.0f64;
    for (a, b) in &ends {
        scale = scale.max(a[0].abs()).max(a[1].abs()).max(b[0].abs()).max(b[1].abs());
    }
    let tol = 1e-9 * scale * 10.0;
    // vertices
    let mut verts: Vec<P> = vec![];
    let mut vid = |p: P| -> usize {
        match verts.iter().position(|q| dist(*q, p) <= tol) {
            Some(i) => i,
            None => {
                verts.push(p);
                verts.len() - 1
            }
        }
    };
    let ev: Vec<(usize, usize)> = ends.iter().map(|(a, b)| (vid(*a), vid(*b))).collect();
    let mut deg = vec![0usize; verts.len()];
    for &(a, b) in &ev {
        if a == b {
            return None;
        }
        deg[a] += 1;
        deg[b] += 1;
    }
    if deg.iter().any(|&d| d > 2) || deg.iter().filter(|&&d| d == 1).count() != 2 {
        return None;
    }
    // start vertex: first-listed curve with a free end
    let mut start = None;
    for (i, &(a, b)) in ev.iter().enumerate() {
        if deg[a] == 1 {
            start = Some(a);
            break;
        }
        if deg[b] == 1 {
            // the chain starts at the OTHER free end
            start = (0..verts.len()).find(|&v| deg[v] == 1 && v != b);
            break;
        }
        let _ = i;
    }
    let mut v = start?;
    let mut used = vec![false; curves.len()];
    let mut out = vec![];
    while out.len() < curves.len() {
        let i = (0..curves.len()).find(|&i| !used[i] && (ev[i].0 == v || ev[i].1 == v))?;
        used[i] = true;
        let c = &curves[i];
        let fwd = ev[i].0 == v;
        let (ta, tb) = if fwd { (c.t0, c.t1) } else { (c.t1, c.t0) };
        v = if fwd { ev[i].1 } else { ev[i].0 };
        out.push(Seg {
            kind: c.kind,
            tag: c.tag.clone(),
            a: c.geom.eval(ta),
            b: c.geom.eval(tb),
            curve: SegGeom { geom: c.geom.clone(), ta, tb },
        });
    }
    Some(out)
}

/// Open sketch chains for surface features (`surfaceRevolve` /
/// `surfaceExtrude` over a sketch without regions): the non-construction
/// curves joined end to end (tolerance 1e-6). Each chain runs in the first
/// entity's direction, later curves are appended (or prepended) and flipped
/// where needed. No intersection splitting.
pub fn open_chains(sk: &Sketch) -> Vec<Vec<Seg>> {
    let (curves, _) = curves_of(sk);
    let seg_of = |c: &Curve, rev: bool| -> Seg {
        let (ta, tb) = if rev { (c.t1, c.t0) } else { (c.t0, c.t1) };
        Seg { kind: c.kind, tag: c.tag.clone(), a: c.geom.eval(ta), b: c.geom.eval(tb), curve: SegGeom { geom: c.geom.clone(), ta, tb } }
    };
    let mut used = vec![false; curves.len()];
    let mut chains = vec![];
    for i in 0..curves.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut chain = vec![seg_of(&curves[i], false)];
        let closed = |ch: &Vec<Seg>| dist(ch[0].a, ch[ch.len() - 1].b) < 1e-6;
        let mut grew = true;
        while grew && !(chain.len() > 1 && closed(&chain)) {
            grew = false;
            for j in 0..curves.len() {
                if used[j] {
                    continue;
                }
                let (tail, head) = (chain[chain.len() - 1].b, chain[0].a);
                let fwd = seg_of(&curves[j], false);
                let rev = seg_of(&curves[j], true);
                if dist(fwd.a, tail) < 1e-6 {
                    chain.push(fwd);
                } else if dist(rev.a, tail) < 1e-6 {
                    chain.push(rev);
                } else if dist(fwd.b, head) < 1e-6 {
                    chain.insert(0, fwd);
                } else if dist(rev.b, head) < 1e-6 {
                    chain.insert(0, rev);
                } else {
                    continue;
                }
                used[j] = true;
                grew = true;
            }
        }
        chains.push(chain);
    }
    chains
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn near_is_dist_within_tol() {
        let v = [0.0, 1.0, -1.0, 1e-9, 0.7e-9, 3.0e-9, 1e300, f64::INFINITY, f64::NEG_INFINITY, f64::NAN];
        for &x in &v {
            for &y in &v {
                for &tol in &[0.0, 1e-9, 1.0, 5.0, f64::INFINITY] {
                    let (a, b) = ([x, y], [0.0, 0.0]);
                    assert_eq!(near(a, b, tol), dist(a, b) <= tol, "{x:e} {y:e} {tol:e}");
                }
            }
        }
    }

    fn sk(src: &str) -> Sketch {
        Sketch::from_json(&ck_json::parse(src).unwrap())
    }

    /// Compare against an oracle `profiles` JSON with tolerance on numbers.
    fn assert_close(got: &Json, want: &Json, path: &str) {
        match (got, want) {
            (Json::Num(a), Json::Num(b)) => assert!((a - b).abs() <= 1e-9 * (1.0 + b.abs()), "{path}: {a} vs {b}"),
            (Json::Arr(a), Json::Arr(b)) => {
                assert_eq!(a.len(), b.len(), "{path}: len\n got {}\nwant {}", ck_json::to_string(got), ck_json::to_string(want));
                for (i, (x, y)) in a.iter().zip(b).enumerate() {
                    assert_close(x, y, &format!("{path}[{i}]"));
                }
            }
            (Json::Obj(a), Json::Obj(b)) => {
                assert_eq!(a.len(), b.len(), "{path}: keys");
                for ((ka, x), (kb, y)) in a.iter().zip(b) {
                    assert_eq!(ka, kb, "{path}");
                    assert_close(x, y, &format!("{path}.{ka}"));
                }
            }
            _ => assert_eq!(got, want, "{path}"),
        }
    }

    fn check(sketch: &str, oracle: &str) {
        let p = profiles(&sk(sketch));
        assert_close(&p.to_json(), &ck_json::parse(oracle).unwrap(), "profiles");
    }

    const RECT: &str = r#"{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}"#;
    const SQ: &str = r#"{"id":"a","x":0,"y":0},{"id":"b","x":10,"y":0},{"id":"c","x":10,"y":10},{"id":"d","x":0,"y":10}"#;

    #[test]
    fn oracle_rect_holes_spline() {
        check(
            r#"{"points":[{"id":"O","x":0,"y":0,"fixed":true},{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20},{"id":"c1","x":10,"y":10},{"id":"c2","x":30,"y":10},{"id":"a1","x":34,"y":10},{"id":"a2","x":26,"y":10},{"id":"q1","x":100,"y":0},{"id":"q2","x":120,"y":0},{"id":"q3","x":110,"y":10},{"id":"s1","x":200,"y":0},{"id":"s2","x":210,"y":5},{"id":"s3","x":220,"y":0}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"},{"type":"circle","id":"e5","c":"c1","r":3},{"type":"arc","id":"e6","c":"c2","p1":"a1","p2":"a2"},{"type":"line","id":"e7","p1":"a2","p2":"a1"},{"type":"line","id":"e8","p1":"q1","p2":"q2"},{"type":"line","id":"e9","p1":"q2","p2":"q3"},{"type":"spline","id":"e10","pts":["s1","s2","s3"]},{"type":"line","id":"e11","p1":"s3","p2":"s1"},{"type":"point","id":"e12","p":"c1"}],"constraints":[]}"#,
            r#"{"regions": [{"outer": [{"kind": "line", "tag": "e1", "a": [0, 0], "b": [40, 0]}, {"kind": "line", "tag": "e2", "a": [40, 0], "b": [40, 20]}, {"kind": "line", "tag": "e3", "a": [40, 20], "b": [0, 20]}, {"kind": "line", "tag": "e4", "a": [0, 20], "b": [0, 0]}], "holes": [[{"kind": "arc", "tag": "e5", "a": [13, 10], "b": [13, 10]}], [{"kind": "line", "tag": "e7", "a": [34, 10], "b": [26, 10]}, {"kind": "arc", "tag": "e6", "a": [26, 10], "b": [34, 10]}]]}, {"outer": [{"kind": "spline", "tag": "e10", "a": [220, 0], "b": [200, 0]}, {"kind": "line", "tag": "e11", "a": [200, 0], "b": [220, 0]}], "holes": []}], "open": false}"#,
        );
    }

    #[test]
    fn oracle_open_flags() {
        check(r#"{"points":[{"id":"a","x":0,"y":0},{"id":"b","x":1,"y":0}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"}]}"#, r#"{"regions":[],"open":true}"#);
        check(r#"{"points":[],"entities":[]}"#, r#"{"regions":[],"open":false}"#);
        check(r#"{"points":[{"id":"a","x":0,"y":0}],"entities":[{"type":"point","id":"e1","p":"a"}]}"#, r#"{"regions":[],"open":false}"#);
        check(r#"{"points":[{"id":"a","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"a","r":5,"construction":true}]}"#, r#"{"regions":[],"open":false}"#);
    }

    #[test]
    fn oracle_concentric_even_odd() {
        check(
            r#"{"points":[{"id":"a","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"a","r":10},{"type":"circle","id":"e2","c":"a","r":5},{"type":"circle","id":"e3","c":"a","r":2}]}"#,
            r#"{"regions": [{"outer": [{"kind": "arc", "tag": "e1", "a": [10, 0], "b": [10, -2.4492935982947065e-15]}], "holes": [[{"kind": "arc", "tag": "e2", "a": [5, -1.2246467991473533e-15], "b": [5, 0]}]]}, {"outer": [{"kind": "arc", "tag": "e3", "a": [2, 0], "b": [2, -4.898587196589413e-16]}], "holes": []}], "open": false}"#,
        );
    }

    #[test]
    fn oracle_two_circles() {
        check(
            r#"{"points":[{"id":"a","x":0,"y":0},{"id":"b","x":6,"y":0}],"entities":[{"type":"circle","id":"e1","c":"a","r":5},{"type":"circle","id":"e2","c":"b","r":5}]}"#,
            r#"{"regions": [{"outer": [{"kind": "arc", "tag": "e1", "a": [3, 4], "b": [2.9999999999999987, -4.000000000000001]}, {"kind": "arc", "tag": "e2", "a": [2.9999999999999996, -3.9999999999999996], "b": [3.000000000000001, 4.000000000000001]}], "holes": []}, {"outer": [{"kind": "arc", "tag": "e1", "a": [2.9999999999999987, -4.000000000000001], "b": [3.000000000000001, 3.9999999999999996]}, {"kind": "arc", "tag": "e2", "a": [3.000000000000001, 4.000000000000001], "b": [2.9999999999999996, -3.9999999999999996]}], "holes": []}, {"outer": [{"kind": "arc", "tag": "e1", "a": [3.000000000000001, 3.9999999999999996], "b": [2.9999999999999987, -4.000000000000001]}, {"kind": "arc", "tag": "e2", "a": [2.9999999999999996, -3.9999999999999996], "b": [3.0000000000000018, 4.000000000000002]}], "holes": []}], "open": false}"#,
        );
    }

    #[test]
    fn oracle_crossing_line_and_diagonal() {
        let pts = format!(r#"{SQ},{{"id":"e","x":5,"y":-5}},{{"id":"f","x":5,"y":15}}"#);
        check(
            &format!(r#"{{"points":[{pts}],"entities":[{RECT},{{"type":"line","id":"e5","p1":"e","p2":"f"}}]}}"#),
            r#"{"regions": [{"outer": [{"kind": "line", "tag": "e1", "a": [0, 0], "b": [5, 0]}, {"kind": "line", "tag": "e5", "a": [5, 0], "b": [5, 10]}, {"kind": "line", "tag": "e3", "a": [5, 10], "b": [0, 10]}, {"kind": "line", "tag": "e4", "a": [0, 10], "b": [0, 0]}], "holes": []}, {"outer": [{"kind": "line", "tag": "e1", "a": [5, 0], "b": [10, 0]}, {"kind": "line", "tag": "e2", "a": [10, 0], "b": [10, 10]}, {"kind": "line", "tag": "e3", "a": [10, 10], "b": [5, 10]}, {"kind": "line", "tag": "e5", "a": [5, 10], "b": [5, 0]}], "holes": []}], "open": false}"#,
        );
        check(
            &format!(r#"{{"points":[{SQ}],"entities":[{RECT},{{"type":"line","id":"e5","p1":"a","p2":"c"}}]}}"#),
            r#"{"regions": [{"outer": [{"kind": "line", "tag": "e1", "a": [0, 0], "b": [10, 0]}, {"kind": "line", "tag": "e2", "a": [10, 0], "b": [10, 10]}, {"kind": "line", "tag": "e5", "a": [10, 10], "b": [0, 0]}], "holes": []}, {"outer": [{"kind": "line", "tag": "e3", "a": [10, 10], "b": [0, 10]}, {"kind": "line", "tag": "e4", "a": [0, 10], "b": [0, 0]}, {"kind": "line", "tag": "e5", "a": [0, 0], "b": [10, 10]}], "holes": []}], "open": false}"#,
        );
    }

    #[test]
    fn oracle_dangling_duplicates_overlaps() {
        let full = r#"{"regions": [{"outer": [{"kind": "line", "tag": "e1", "a": [0, 0], "b": [10, 0]}, {"kind": "line", "tag": "e2", "a": [10, 0], "b": [10, 10]}, {"kind": "line", "tag": "e3", "a": [10, 10], "b": [0, 10]}, {"kind": "line", "tag": "e4", "a": [0, 10], "b": [0, 0]}], "holes": []}], "open": false}"#;
        // dangling spur into the interior
        check(&format!(r#"{{"points":[{SQ},{{"id":"e","x":5,"y":5}}],"entities":[{RECT},{{"type":"line","id":"e5","p1":"a","p2":"e"}}]}}"#), full);
        // duplicate of e1
        check(&format!(r#"{{"points":[{SQ}],"entities":[{RECT},{{"type":"line","id":"e5","p1":"a","p2":"b"}}]}}"#), full);
        // collinear half-overlap: not split
        check(&format!(r#"{{"points":[{SQ},{{"id":"m","x":5,"y":0}}],"entities":[{RECT},{{"type":"line","id":"e5","p1":"m","p2":"b"}}]}}"#), full);
        // detached line next to a closed loop
        check(&format!(r#"{{"points":[{SQ},{{"id":"m","x":20,"y":20}},{{"id":"n","x":30,"y":20}}],"entities":[{RECT},{{"type":"line","id":"e5","p1":"m","p2":"n"}}]}}"#), full);
    }

    #[test]
    fn oracle_ellipse_cvspline_closed_spline() {
        check(
            r#"{"points":[{"id":"c","x":0,"y":0},{"id":"p","x":10,"y":0}],"entities":[{"type":"ellipse","id":"e1","c":"c","p":"p","r":4}]}"#,
            r#"{"regions": [{"outer": [{"kind": "arc", "tag": "e1", "a": [10, 0], "b": [10, -9.797174393178826e-16]}], "holes": []}], "open": false}"#,
        );
        check(
            r#"{"points":[{"id":"a","x":0,"y":0},{"id":"b","x":10,"y":10},{"id":"c","x":20,"y":0}],"entities":[{"type":"cvspline","id":"e1","pts":["a","b","c"],"degree":2},{"type":"line","id":"e2","p1":"c","p2":"a"}]}"#,
            r#"{"regions": [{"outer": [{"kind": "spline", "tag": "e1", "a": [20, 0], "b": [0, 0]}, {"kind": "line", "tag": "e2", "a": [0, 0], "b": [20, 0]}], "holes": []}], "open": false}"#,
        );
        check(
            r#"{"points":[{"id":"a","x":0,"y":0},{"id":"b","x":10,"y":10},{"id":"c","x":20,"y":0}],"entities":[{"type":"spline","id":"e1","pts":["a","b","c"],"closed":true}]}"#,
            r#"{"regions": [{"outer": [{"kind": "spline", "tag": "e1", "a": [19.571067811865476, 3.693980625181293], "b": [0, 0]}, {"kind": "spline", "tag": "e1", "a": [0, 0], "b": [19.571067811865476, 3.693980625181293]}], "holes": []}], "open": false}"#,
        );
        check(
            r#"{"points":[{"id":"a","x":0,"y":0},{"id":"b","x":10,"y":10},{"id":"c","x":20,"y":0},{"id":"d","x":10,"y":-5},{"id":"e","x":10,"y":20}],"entities":[{"type":"spline","id":"e1","pts":["a","b","c"]},{"type":"line","id":"e2","p1":"c","p2":"a"},{"type":"line","id":"e3","p1":"d","p2":"e"}]}"#,
            r#"{"regions": [{"outer": [{"kind": "spline", "tag": "e1", "a": [10, 10], "b": [0, 0]}, {"kind": "line", "tag": "e2", "a": [0, 0], "b": [10, 0]}, {"kind": "line", "tag": "e3", "a": [10, 0], "b": [10, 10]}], "holes": []}, {"outer": [{"kind": "spline", "tag": "e1", "a": [20, 0], "b": [10, 10]}, {"kind": "line", "tag": "e3", "a": [10, 10], "b": [10, 0]}, {"kind": "line", "tag": "e2", "a": [10, 0], "b": [20, 0]}], "holes": []}], "open": false}"#,
        );
    }

    /// Oracle: a solved rectangle; the kernel's segment ends differ from the
    /// points in the last ulps (TODO: bit-exact piece evaluation).
    #[test]
    fn oracle_line_param_rounding() {
        check(
            r#"{"points":[{"id":"p1","x":-9.499999902516906,"y":0.50000009027764},{"id":"p2","x":20.500000097511588,"y":0.50000009027764},{"id":"p3","x":20.500000097513997,"y":5.499999999894265},{"id":"p4","x":-9.499999902526271,"y":5.499999999894264}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}]}"#,
            r#"{"regions": [{"outer": [{"kind": "line", "tag": "e1", "a": [-9.499999902516906, 0.50000009027764], "b": [20.500000097511588, 0.50000009027764]}, {"kind": "line", "tag": "e2", "a": [20.500000097511588, 0.50000009027764], "b": [20.500000097513997, 5.499999999894264]}, {"kind": "line", "tag": "e3", "a": [20.500000097513997, 5.499999999894265], "b": [-9.499999902526266, 5.499999999894264]}, {"kind": "line", "tag": "e4", "a": [-9.499999902526271, 5.499999999894264], "b": [-9.499999902516906, 0.5000000902776405]}], "holes": []}], "open": false}"#,
        );
    }
}
