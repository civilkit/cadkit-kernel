//! `knurlBand`: a diamond or pyramid knurl built directly as faces, then cut from the body in one boolean.
//!
//! ```json
//! {"type":"knurlBand","id":"F5","axis":"z","center":[0,0],"radius":10,"from":0,"to":12,
//!  "pattern":"diamond","count":24,"depth":0.65,"angle":90,"helixAngle":30}
//! ```
//!
//! * `axis` (`x`, `y`, `z`, default `z`), `center` (the two world coordinates of the axis line: `[x, y]` for z, `[x, z]` for y,
//!   `[y, z]` for x), `radius` (the cylinder being knurled), `from` / `to` (axial range, world coordinates).
//! * `pattern`: `diamond` (two crossed sets of V grooves turning `helixAngle` degrees from the axis, default 30) or
//!   `pyramid` (axial V grooves crossed by ring V grooves; `ringPitch`, default the groove pitch, is rounded to a whole number
//!   of rings over the band). `count` grooves round the circumference (per hand for a diamond), `depth` (default pitch / 4),
//!   `angle` included angle of the V in degrees (default 90).
//! * Cone or frustum: `radius2` is the radius at `to` (`radius` stays the radius at `from`; absent or equal = a cylinder, exactly as
//!   before). The radius varies linearly with the axial coordinate. `count` grooves stay round the circumference, so the pitch narrows
//!   towards the small end, and the pattern is the cylinder's pattern scaled with the local radius: `depth` (measured along the
//!   surface normal) and `angle` hold at the `from` end and the depth, groove width and ring pitch shrink with the radius, so the
//!   V angle is the same everywhere and a diamond keeps its `helixAngle` (its grooves are constant angle spirals on the cone). The
//!   lattice is laid in conformal coordinates of the cone (arc at the `from` radius, and the axial coordinate w = r0 sec / k ln(r / r0)
//!   for the slope k = (radius2 - radius) / (to - from)); the groove bottoms are placed radially, depth / cos(half angle) below the
//!   cone. Refused: `radius2` not positive, a radius below max(0.5 mm, a tenth of the larger one) at the small end (the apex), a half
//!   angle above 45 degrees (`MAX_HALF_ANGLE`), a depth too deep for the lands (with `maxSize`).
//! * The knurled surface is a known piecewise linear function of the position on the band (groove depth = the deeper of the
//!   two groove sets), so its facets are generated directly: one lattice cell is a fixed set of triangles, cells are clipped to
//!   the band. The facets plus a closed polygonal envelope above the cylinder form a tool solid whose faces never meet each other,
//!   so the single cut costs a number of face/face tests linear in the facet count (the grooves are never cut one set against the
//!   other). Facets are planar triangles: the land between grooves is cylindrical in the result (the cut leaves the host cylinder
//!   face), the groove flanks are triangles through exact surface points.
//! * `profile`: `v` (default) or `round`, a circular arc `depth` deep and `width` wide at the surface (default 2 * depth, a half
//!   circle; cylinders only). The arc is drawn as a few chords per side with the arc's own area, and every flank becomes that many
//!   rows of facets, so a round knurl too costs one cut (cut as helical sweeps, set against set, it runs out of the time budget).
//! * Faces of the tool are named `<id>.K<n>`. The result is checked (the tool is a closed manifold,
//!   the cut removed volume, the result is not less valid than the body, still one lump per lump).
//! * Errors: `nothingToCut` (no body), `invalidValue {field, detail}` (a groove too deep for the radius or the spacing
//!   also carries `maxSize` (depth), see max_size.rs), `knurlBandTooLarge`, `knurlBandInvalid {detail}`,
//!   `booleanFailed` and the other boolean errors, `cutNoEffect` (the band is not on the body).

use super::extrude::Combine;
use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::Vec3;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_topo::body::{Body, FaceName, VertexId};
use std::collections::HashMap;

pub const KNURL_BAND_TOO_LARGE: &str = "knurlBandTooLarge";
pub const KNURL_BAND_INVALID: &str = "knurlBandInvalid";
/// Most facets the tool may have.
pub const MAX_FACETS: usize = 60_000;

fn bad(field: &str, detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str(field.into())).with("detail", Json::Str(detail.into()))
}
fn invalid(detail: String) -> FeatureError {
    FeatureError::new(KNURL_BAND_INVALID).with("detail", Json::Str(detail))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Pattern {
    Diamond,
    Pyramid,
}

/// Parsed and checked request.
#[derive(Debug, Clone)]
pub struct Spec {
    pub pattern: Pattern,
    /// Point on the axis at axial coordinate 0, unit axis, unit reference direction (angle 0).
    pub o: Vec3,
    pub d: Vec3,
    pub ex: Vec3,
    /// Radius at `from`.
    pub radius: f64,
    /// Radius at `to`; equal to `radius` for a cylinder.
    pub radius2: f64,
    pub from: f64,
    pub len: f64,
    /// Length of the band in the lattice's axial coordinate (`len` for a cylinder, see [`Spec::z_of_w`]).
    pub wlen: f64,
    pub count: usize,
    pub depth: f64,
    /// Half width of a groove at the surface (arc length).
    pub half: f64,
    /// Diamond: tan(helix angle). Pyramid: axial ring spacing.
    pub slope: f64,
    pub rings: usize,
}

/// The cross section of a groove, as half of it from the middle out: points (arc length from the middle, depth below the
/// surface), the first `(0, depth)`, the last `(half, 0)`.
#[derive(Debug, Clone, PartialEq)]
pub struct Section(Vec<(f64, f64)>);

/// Chord error (mm) up to which a round groove's arc is drawn, with 2 to 6 chords per side.
const ROUND_CHORD: f64 = 0.03;

impl Section {
    pub fn v(depth: f64, half: f64) -> Section {
        Section(vec![(0.0, depth), (half, 0.0)])
    }
    /// A circular arc `depth` deep and `2 half` wide, `half >= depth` (a half circle at most): chords whose inner nodes lie
    /// a little outside the arc, so that the polygon has exactly the arc's area.
    pub fn round(depth: f64, half: f64) -> Section {
        let rho = (depth * depth + half * half) / (2.0 * depth);
        let phi = half.atan2(rho - depth); // from the middle to the edge, at most a quarter turn
        let step = 2.0 * (1.0 - ROUND_CHORD / rho).clamp(0.0, 1.0).acos();
        let m = ((phi / step).ceil() as usize).clamp(2, 6);
        let nodes = |k: f64| -> Vec<(f64, f64)> {
            (0..=m)
                .map(|i| {
                    let a = phi * i as f64 / m as f64;
                    if i == m { (half, 0.0) } else { (rho * k * a.sin(), rho * k * a.cos() - (rho - depth)) }
                })
                .collect()
        };
        let area = |n: &[(f64, f64)]| -> f64 { n.windows(2).map(|w| (w[1].0 - w[0].0) * (w[0].1 + w[1].1) / 2.0).sum() };
        let want = (phi * rho * rho - half * (rho - depth)) / 2.0;
        // the area grows with k; the chords on the arc (k = 1) fall short of it by less than phi^2 / 6 m^2
        let (mut lo, mut hi) = (1.0, 1.2);
        for _ in 0..50 {
            let k = (lo + hi) / 2.0;
            if area(&nodes(k)) < want { lo = k } else { hi = k }
        }
        Section(nodes(lo))
    }
}

/// Smallest radius at the small end, and the steepest half angle (degrees) of the cone, that the facets are built for.
pub const MIN_RADIUS: f64 = 0.5;
pub const MAX_HALF_ANGLE: f64 = 45.0;

impl Spec {
    pub fn is_cone(&self) -> bool {
        (self.radius2 - self.radius).abs() > 1e-9 * self.radius
    }
    /// Radius change per unit of axial length.
    pub fn slope_k(&self) -> f64 {
        if self.is_cone() {
            (self.radius2 - self.radius) / self.len
        } else {
            0.0
        }
    }
    /// sec of the cone's half angle (1 for a cylinder).
    pub fn sec(&self) -> f64 {
        let k = self.slope_k();
        (1.0 + k * k).sqrt()
    }
    /// Axial position (from the band start) of the lattice coordinate `w`: the lattice is conformal on the cone, so along the axis
    /// it follows w = r0 sec / k ln(r / r0).
    pub fn z_of_w(&self, w: f64) -> f64 {
        if !self.is_cone() {
            return w;
        }
        let k = self.slope_k();
        let r = self.radius * (k * w / (self.radius * self.sec())).exp();
        (r - self.radius) / k
    }
    pub fn radius_at(&self, z: f64) -> f64 {
        self.radius + self.slope_k() * z
    }
}

fn parse(state: &RegenState, f: &Feature) -> Result<(Spec, Section), FeatureError> {
    let num = |k: &str, def: f64| -> Result<f64, FeatureError> {
        let v = state.num(f, k, def)?;
        if !v.is_finite() {
            return Err(bad(k, "must be a finite number"));
        }
        Ok(v)
    };
    let axis = f.raw.get_str("axis").unwrap_or("z");
    let (d, ex, ci) = match axis {
        "z" => (Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0), (0usize, 1usize)),
        "y" => (Vec3::new(0.0, 1.0, 0.0), Vec3::new(1.0, 0.0, 0.0), (0, 2)),
        "x" => (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), (1, 2)),
        _ => return Err(bad("axis", "x, y or z")),
    };
    let mut c = [0.0f64; 2];
    if let Some(Json::Arr(a)) = f.raw.get("center") {
        if a.len() != 2 {
            return Err(bad("center", "two coordinates"));
        }
        for k in 0..2 {
            c[k] = crate::expr::eval_field(Some(&a[k]), &state.vars, 0.0).map_err(FeatureError::new)?;
        }
    }
    let mut o = [0.0f64; 3];
    o[ci.0] = c[0];
    o[ci.1] = c[1];
    let o = Vec3::new(o[0], o[1], o[2]);
    let radius = num("radius", 0.0)?;
    let (from, to) = (num("from", 0.0)?, num("to", 0.0)?);
    if !(radius > 0.0) {
        return Err(bad("radius", "must be positive"));
    }
    if !(to > from) {
        return Err(bad("to", "must be greater than from"));
    }
    let radius2 = if f.raw.get("radius2").is_some() { num("radius2", radius)? } else { radius };
    let len0 = to - from;
    let cone = (radius2 - radius).abs() > 1e-9 * radius;
    let sec = if cone { (1.0 + ((radius2 - radius) / len0).powi(2)).sqrt() } else { 1.0 };
    if cone {
        let (rmin, rmax) = (radius.min(radius2), radius.max(radius2));
        let k = (radius2 - radius) / len0;
        let apex = if k != 0.0 { from - radius / k } else { f64::INFINITY };
        if !(radius2 > 0.0) {
            return Err(bad("radius2", &format!("must be positive: this cone reaches its apex at {apex:.3} on the axis, so the band cannot end at radius {radius2}")));
        }
        let floor = MIN_RADIUS.max(0.1 * rmax);
        if rmin < floor {
            return Err(bad("radius2", &format!("the small end of the band has radius {rmin:.3}, too close to the apex (at {apex:.3} on the axis) to knurl; keep it at {floor:.3} mm or more")));
        }
        let half_angle = k.abs().atan().to_degrees();
        if half_angle > MAX_HALF_ANGLE {
            let need = if k < 0.0 { radius - len0 * MAX_HALF_ANGLE.to_radians().tan() } else { radius + len0 * MAX_HALF_ANGLE.to_radians().tan() };
            return Err(bad("radius2", &format!("the cone's half angle is {half_angle:.1} degrees, steeper than the {MAX_HALF_ANGLE} the facets are built for; {} radius2 {:.3} or the band shorter", if k < 0.0 { "use at least" } else { "use at most" }, need)));
        }
    }
    let pattern = match f.raw.get_str("pattern").unwrap_or("diamond") {
        "diamond" => Pattern::Diamond,
        "pyramid" => Pattern::Pyramid,
        _ => return Err(bad("pattern", "diamond or pyramid (straight grooves are one extrude cut)")),
    };
    let round = match f.raw.get_str("profile") {
        None | Some("v") => false,
        Some("round") if cone => return Err(bad("profile", "round grooves are built on a cylinder; use the v profile on a cone")),
        Some("round") => true,
        Some(_) => return Err(bad("profile", "v or round")),
    };
    let circ = std::f64::consts::TAU * radius;
    let count = match (f.raw.get("count"), f.raw.get("pitch")) {
        (Some(_), _) => num("count", 0.0)?.round(),
        (None, Some(_)) => (circ / num("pitch", 0.0)?).round(),
        _ => return Err(bad("count", "give count or pitch")),
    };
    if !(6.0..=2000.0).contains(&count) {
        return Err(bad("count", "between 6 and 2000 grooves round the circumference"));
    }
    let count = count as usize;
    let pitch = circ / count as f64;
    let depth = num("depth", pitch / 4.0)?;
    let angle = num("angle", 90.0)?.to_radians();
    let width = if round && f.raw.get("width").is_some() { Some(num("width", 0.0)?) } else { None };
    // the deepest groove these checks pass: below the radius, and a land left between grooves (below)
    let deepest = |e: FeatureError| {
        if !(angle > 0.0 && angle < std::f64::consts::PI) {
            return e;
        }
        // a pyramid's rings must leave a land too (`ringPitch`, checked below)
        let spacing = match pattern {
            Pattern::Pyramid => num("ringPitch", pitch).unwrap_or(pitch).min(pitch),
            Pattern::Diamond => pitch,
        };
        // (a round groove is at least twice as wide as deep)
        let by_width = if round { width.unwrap_or(0.9 * spacing).min(0.9 * spacing) / 2.0 } else { 0.9 * spacing / (2.0 * (angle / 2.0).tan()) };
        let max = super::max_size::floor_nice(by_width.min(radius / sec - 1e-6));
        if max > 0.0 && max < depth {
            super::max_size::with_max_size(e, "depth", max, "mm")
        } else {
            e
        }
    };
    // (on a cone the groove is cut radially, depth * sec deep, at every radius in proportion, so the smallest radius is judged by the same test)
    if !(depth > 0.0) || depth * sec >= radius {
        return Err(deepest(bad("depth", if cone { "positive and smaller than the radius at the from end (over the cone's secant)" } else { "positive and smaller than the radius" })));
    }
    if !(angle > 0.0 && angle < std::f64::consts::PI) {
        return Err(bad("angle", "between 0 and 180 degrees"));
    }
    let half = if round { width.unwrap_or(2.0 * depth) / 2.0 } else { depth * (angle / 2.0).tan() };
    if round && !(half >= depth * (1.0 - 1e-9)) {
        return Err(deepest(bad("width", "a round groove must be at least twice as wide at the surface as it is deep (narrower, its walls would overhang)")));
    }
    let len = len0;
    let wlen = if cone { radius * sec / ((radius2 - radius) / len0) * (radius2 / radius).ln() } else { len };
    // grooves must leave a land between them (the helper's rule: 2 half <= 0.9 of the spacing)
    if 2.0 * half > 0.9 * pitch {
        let max_n = (0.9 * circ / (2.0 * half)).floor();
        return Err(deepest(bad("count", &format!("{count} grooves of width {:.3} overlap; use at most {max_n} or a smaller depth", 2.0 * half))));
    }
    let (slope, rings) = match pattern {
        Pattern::Diamond => {
            let ha = num("helixAngle", 30.0)?;
            if !(ha > 0.0 && ha < 80.0) {
                return Err(bad("helixAngle", "between 0 and 80 degrees"));
            }
            (ha.to_radians().tan(), 0)
        }
        Pattern::Pyramid => {
            let rp = num("ringPitch", pitch)?;
            if !(rp > 2.0 * half / 0.9) {
                return Err(bad("ringPitch", "too small for the groove width"));
            }
            let m = ((wlen / rp).floor() as usize).max(1);
            (wlen / m as f64, m)
        }
    };
    let section = if round { Section::round(depth, half.max(depth)) } else { Section::v(depth, half) };
    Ok((Spec { pattern, o, d, ex, radius, radius2, from, len, wlen, count, depth, half, slope, rings }, section))
}

/// Welds points by position (a cell hash, as the importers do).
struct Weld {
    tol: f64,
    cells: HashMap<(i64, i64, i64), Vec<u32>>,
    pts: Vec<Vec3>,
}

impl Weld {
    fn new(tol: f64) -> Weld {
        Weld { tol, cells: HashMap::new(), pts: vec![] }
    }
    fn key(&self, p: Vec3) -> (i64, i64, i64) {
        ((p.x / self.tol).floor() as i64, (p.y / self.tol).floor() as i64, (p.z / self.tol).floor() as i64)
    }
    fn add(&mut self, p: Vec3) -> u32 {
        let k = self.key(p);
        for dx in -1..=1i64 {
            for dy in -1..=1i64 {
                for dz in -1..=1i64 {
                    if let Some(v) = self.cells.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) {
                        for &i in v {
                            if self.pts[i as usize].dist2(p) <= self.tol * self.tol {
                                return i;
                            }
                        }
                    }
                }
            }
        }
        let i = self.pts.len() as u32;
        self.pts.push(p);
        self.cells.entry(k).or_default().push(i);
        i
    }
}

/// Clip a convex planar polygon to the slab `0 <= axial <= len` in 3D (the new points lie on the polygon's edges, so a planar
/// polygon stays planar).
fn clip_slab(poly: &[Vec3], o: Vec3, d: Vec3, from: f64, len: f64) -> Vec<Vec3> {
    let mut cur: Vec<Vec3> = poly.to_vec();
    for (bound, keep_above) in [(0.0, true), (len, false)] {
        if cur.is_empty() {
            break;
        }
        let ax = |p: Vec3| (p - o).dot(d) - from - bound;
        let mut out: Vec<Vec3> = Vec::with_capacity(cur.len() + 2);
        for i in 0..cur.len() {
            let (a, b) = (cur[i], cur[(i + 1) % cur.len()]);
            let (fa, fb) = (ax(a), ax(b));
            let (ia, ib) = (if keep_above { fa >= 0.0 } else { fa <= 0.0 }, if keep_above { fb >= 0.0 } else { fb <= 0.0 });
            if ia {
                out.push(a);
            }
            if ia != ib {
                let t = fa / (fa - fb);
                out.push(a + (b - a) * t);
            }
        }
        cur = out;
    }
    cur
}

/// A polygon of the tool: rings of weld indices (outer first), plane normal.
struct Poly {
    rings: Vec<Vec<u32>>,
    n: Vec3,
}

fn newell(pts: &[Vec3]) -> Vec3 {
    let mut a = Vec3::new(0.0, 0.0, 0.0);
    for i in 0..pts.len() {
        let (p, q) = (pts[i], pts[(i + 1) % pts.len()]);
        a = a + Vec3::new((p.y - q.y) * (p.z + q.z), (p.z - q.z) * (p.x + q.x), (p.x - q.x) * (p.y + q.y));
    }
    a
}

/// The facets of the knurled surface, clipped to the band. Per lattice cell (the groove crossing at the origin, cell edges
/// along the two groove sets): the four flanks (two of each set; each one runs from this crossing to the next one, with the
/// groove bottom as an edge) and the land between four crossings. Each is one polygon, planar for a pyramid and nearly planar
/// for a diamond (the caller splits it into triangles then). `levels`: the groove section from its bottom to the land, as
/// (distance from the groove's middle over `half`, depth); a flank has one row of polygons between two levels. Both groove sets
/// have the same section, so where they cross the nearer groove's middle decides and the rows turn the corner on the mitre.
fn lattice(s: &Spec, half: f64, kx: usize, ky: usize, levels: &[(f64, f64)], place: &dyn Fn(f64, f64, f64) -> Vec3) -> Vec<(Vec<Vec3>, Option<Vec3>)> {
    let n = s.count as f64;
    let p = std::f64::consts::TAU * s.radius / n;
    let (q1, q2, to_uz, cells): (f64, f64, Box<dyn Fn(f64, f64) -> (f64, f64)>, Vec<(f64, f64)>) = match s.pattern {
        Pattern::Diamond => {
            let m = s.slope;
            let mut cells = vec![];
            let a_hi = (2.0 * m * s.wlen / p).ceil() as i64 + 2;
            for a in -2..=a_hi {
                // cells (i, j) with j - i = a and i + j = b in [0, 2 count)
                let mut b = if a.rem_euclid(2) == 0 { 0 } else { 1 };
                while b < 2 * s.count as i64 {
                    cells.push((((b - a) / 2) as f64, ((b + a) / 2) as f64));
                    b += 2;
                }
            }
            (half / p, half / p, Box::new(move |x1, x2| (p * (x1 + x2) / 2.0, p * (x2 - x1) / (2.0 * m))), cells)
        }
        Pattern::Pyramid => {
            let step = s.slope;
            let mut cells = vec![];
            for i in 0..s.count {
                for k in -1..=(s.rings as i64) {
                    cells.push((i as f64, k as f64));
                }
            }
            (half / p, half / step, Box::new(move |x1, x2| (p * x1, step * (x2 + 0.5))), cells)
        }
    };
    // The polygons of a cell, as (offset, offset, depth) from the crossing, each flank cut into strips so that the chords of the
    // groove bottoms stay short (kx strips along the first groove set's direction, ky along the second): strip j of a flank runs
    // between the nodes j / k and (j + 1) / k of its two levels, so neighbours (and the land, whose edges carry the same
    // nodes) meet without T-junctions.
    let along = |q: f64, t: f64, a: f64| q * t + (1.0 - 2.0 * (q * t)) * a;
    let sx = |a: f64| along(q1, 1.0, a);
    let ty = |a: f64| along(q2, 1.0, a);
    let mut shapes: Vec<Vec<(f64, f64, f64)>> = vec![];
    for w in levels.windows(2) {
        let ((t0, h0), (t1, h1)) = (w[0], w[1]);
        for j in 0..ky {
            let (a0, a1) = (j as f64 / ky as f64, (j + 1) as f64 / ky as f64);
            let (lo, hi) = (|a: f64| along(q2, t0, a), |a: f64| along(q2, t1, a));
            shapes.push(vec![(q1 * t0, lo(a0), h0), (q1 * t1, hi(a0), h1), (q1 * t1, hi(a1), h1), (q1 * t0, lo(a1), h0)]);
            shapes.push(vec![(-q1 * t0, lo(a0), h0), (-q1 * t0, lo(a1), h0), (-q1 * t1, hi(a1), h1), (-q1 * t1, hi(a0), h1)]);
        }
        for j in 0..kx {
            let (a0, a1) = (j as f64 / kx as f64, (j + 1) as f64 / kx as f64);
            let (lo, hi) = (|a: f64| along(q1, t0, a), |a: f64| along(q1, t1, a));
            shapes.push(vec![(lo(a0), q2 * t0, h0), (lo(a1), q2 * t0, h0), (hi(a1), q2 * t1, h1), (hi(a0), q2 * t1, h1)]);
            shapes.push(vec![(lo(a0), -q2 * t0, h0), (hi(a0), -q2 * t1, h1), (hi(a1), -q2 * t1, h1), (lo(a1), -q2 * t0, h0)]);
        }
    }
    if kx == 1 && ky == 1 {
        shapes.push(vec![(q1, q2, 0.0), (1.0 - q1, q2, 0.0), (1.0 - q1, 1.0 - q2, 0.0), (q1, 1.0 - q2, 0.0)]);
    } else {
        // the land, a fan round its middle over the boundary nodes
        let mut ring: Vec<(f64, f64, f64)> = vec![];
        for i in 0..kx {
            ring.push((sx(i as f64 / kx as f64), q2, 0.0));
        }
        for j in 0..ky {
            ring.push((1.0 - q1, ty(j as f64 / ky as f64), 0.0));
        }
        for i in (1..=kx).rev() {
            ring.push((sx(i as f64 / kx as f64), 1.0 - q2, 0.0));
        }
        for j in (1..=ky).rev() {
            ring.push((q1, ty(j as f64 / ky as f64), 0.0));
        }
        for k in 0..ring.len() {
            shapes.push(vec![(0.5, 0.5, 0.0), ring[k], ring[(k + 1) % ring.len()]]);
        }
    }
    let (o, ax) = (s.o, s.d);
    let mut out: Vec<(Vec<Vec3>, Option<Vec3>)> = vec![];
    for &(i, j) in &cells {
        for sh in &shapes {
            let uzh: Vec<(f64, f64, f64)> = sh
                .iter()
                .map(|&(a, b, h)| {
                    let (u, z) = to_uz(i + a, j + b);
                    (u, z, h)
                })
                .collect();
            let poly: Vec<Vec3> = uzh.iter().map(|&(u, z, h)| place(u, z, h)).collect();
            // the point of the ideal (planar in u, z, h) facet at the middle of a quad: the diagonal of a warped quad is chosen by it
            let k = uzh.len() as f64;
            let centre = place(uzh.iter().map(|v| v.0).sum::<f64>() / k, uzh.iter().map(|v| v.1).sum::<f64>() / k, uzh.iter().map(|v| v.2).sum::<f64>() / k);
            let (mut zmin, mut zmax) = (f64::INFINITY, f64::NEG_INFINITY);
            for v in &poly {
                let z = (*v - o).dot(ax) - s.from;
                zmin = zmin.min(z);
                zmax = zmax.max(z);
            }
            let eps = 1e-9 * (1.0 + s.len);
            if zmax <= eps || zmin >= s.len - eps {
                continue;
            }
            if zmin >= -eps && zmax <= s.len + eps {
                out.push((poly, Some(centre)));
                continue;
            }
            let c = clip_slab(&poly, o, ax, s.from, s.len);
            if c.len() >= 3 {
                out.push((c, None));
            }
        }
    }
    out
}

/// The tool solid of V grooves, see [`tool_with`].
pub fn tool(id: &str, s: &Spec) -> Result<Body, FeatureError> {
    tool_with(id, s, &Section::v(s.depth, s.half))
}

/// The tool solid: facets, a closed polygonal envelope above the cylinder, the two end walls. `section` is the grooves' section,
/// `s.depth` deep and `s.half` wide each side.
pub fn tool_with(id: &str, s: &Spec, section: &Section) -> Result<Body, FeatureError> {
    let r = s.radius;
    let p = std::f64::consts::TAU * r / s.count as f64;
    // Groove bottoms between two crossings are chords, deeper in the middle than the ideal circle by the sagitta. The crossings are
    // raised by a part of it (2/3 for a diamond, 1/2 for a pyramid, which has straight bottoms too), which balances the straight and chord bottoms (the removed volume then matches the
    // ideal surface to about a percent).
    let node_gap = if s.pattern == Pattern::Diamond { p / 2.0 } else { p };
    let sag_of = |gap: f64| (r - s.depth) * (1.0 - (gap / (2.0 * r)).cos());
    // strips per bottom chord so that the sagitta stays within a sixth of the depth (a diamond cuts both sets along chords, a
    // pyramid only the ring set; the axial grooves are straight and need none)
    let strips = ((sag_of(node_gap) / s.depth / 0.15).sqrt().ceil() as usize).clamp(1, 8);
    let (kx, ky) = if s.pattern == Pattern::Diamond { (strips, strips) } else { (strips, 1) };
    let sag = sag_of(node_gap / strips as f64);
    // a diamond has chords only (the mean sag of a chord is 2/3 of its sagitta); a pyramid has one straight and one chord set
    let eps = sag * if s.pattern == Pattern::Diamond { 2.0 / 3.0 } else { 0.5 };
    let dd = s.depth - eps;
    // Land facets are chords too: the land is lifted above the cylinder so they never dip into the material. The flank then
    // starts higher than the cylinder, so the lattice half width grows by the same ratio and the flank crosses the cylinder
    // exactly where the ideal groove edge is.
    // (of a round groove the outermost chord runs on up to the land)
    let inner = section.0[section.0.len() - 2];
    let widened = |lift: f64| {
        if section.0.len() == 2 {
            s.half * (1.0 + lift / dd)
        } else {
            s.half + lift * (s.half - inner.0) / (inner.1 * dd / s.depth)
        }
    };
    let delta0 = 0.01 * s.depth;
    let mut lift = delta0;
    let mut half = s.half;
    for _ in 0..6 {
        half = widened(lift);
        // the land is one quad, or a fan round its middle when the flanks are cut into strips (half the reach)
        let span = (p - 2.0 * half) / r / if strips == 1 { 1.0 } else { 2.0 };
        lift = (r + delta0) / (span.max(0.0) / 2.0).min(1.2).cos() - r;
    }
    half = widened(lift);
    if 2.0 * half > 0.95 * p {
        return Err(invalid(format!("{} grooves of this width leave lands too wide to build as facets (the lattice would need {:.3} mm of groove at a pitch of {:.3}); use more grooves, a larger depth or the boolean method", s.count, 2.0 * half, p)));
    }
    if s.pattern == Pattern::Pyramid && 2.0 * half > 0.95 * s.slope {
        return Err(invalid(format!("the rings are too close for facets of this groove width ({:.3} mm of groove at a ring pitch of {:.3}); use a larger ringPitch or the boolean method", 2.0 * half, s.slope)));
    }
    let ey = s.d.cross(s.ex);
    let rad_of = |h: f64| r + lift - h * (dd + lift) / s.depth;
    // `w` is the lattice's axial coordinate (the axial coordinate on a cylinder). On a cone the point is on the radial line at that
    // axial position, `sec` times the depth (the depth along the normal) and scaled with the local radius.
    let (cone, sec) = (s.is_cone(), s.sec());
    let place = |u: f64, w: f64, h: f64| -> Vec3 {
        let th = u / r;
        let (z, rad) = if cone {
            let z = s.z_of_w(w);
            let rz = s.radius_at(z);
            (z, rz + (lift - h * (dd + lift) / s.depth) * (rz / r) * sec)
        } else {
            (w, rad_of(h))
        };
        s.o + s.d * (s.from + z) + (s.ex * th.cos() + ey * th.sin()) * rad
    };
    // the section on the lattice: its depths shrink with the raised bottom (dd) and are counted from the lifted land, in the
    // unit of `place` (0 the land, `s.depth` the bottom)
    let last = section.0.len() - 1;
    let levels: Vec<(f64, f64)> = section
        .0
        .iter()
        .enumerate()
        .map(|(k, &(x, y))| match k {
            0 => (0.0, s.depth),
            _ if k == last => (1.0, 0.0),
            _ => (x / half, (y * dd / s.depth + lift) * s.depth / (dd + lift)),
        })
        .collect();
    let polys = lattice(s, half, kx, ky, &levels, &place);
    if polys.len() * 2 > MAX_FACETS {
        return Err(FeatureError::new(KNURL_BAND_TOO_LARGE).with("facets", Json::Num((polys.len() * 2) as f64)).with("max", Json::Num(MAX_FACETS as f64)));
    }
    let mut weld = Weld::new(1e-7 * (1.0 + r));
    let mut faces: Vec<Poly> = vec![];
    let plane_tol = 1e-9 * (1.0 + r);
    for (poly, centre) in &polys {
        let mut ids: Vec<u32> = Vec::with_capacity(poly.len());
        for v in poly {
            let id = weld.add(*v);
            if ids.last() != Some(&id) {
                ids.push(id);
            }
        }
        while ids.len() > 1 && ids[0] == ids[ids.len() - 1] {
            ids.pop();
        }
        if ids.len() < 3 {
            continue;
        }
        let mut pts: Vec<Vec3> = ids.iter().map(|&i| weld.pts[i as usize]).collect();
        let nw = newell(&pts);
        if nw.len() < 1e-12 {
            continue;
        }
        let nn = nw.normalize();
        // one planar polygon, else a fan of triangles
        if ids.len() == 3 || pts.iter().all(|q| (*q - pts[0]).dot(nn).abs() <= plane_tol) {
            faces.push(Poly { rings: vec![ids], n: nn });
            continue;
        }
        // a warped quad: the diagonal whose middle is nearer the ideal middle of the facet
        if ids.len() == 4 {
            if let Some(c) = centre {
                let m02 = (pts[0] + pts[2]) * 0.5;
                let m13 = (pts[1] + pts[3]) * 0.5;
                if m13.dist2(*c) > m02.dist2(*c) {
                    ids.rotate_left(1);
                    pts.rotate_left(1);
                }
            }
        }
        for k in 1..ids.len() - 1 {
            let t = [ids[0], ids[k], ids[k + 1]];
            let tp = [pts[0], pts[k], pts[k + 1]];
            let nrm = (tp[1] - tp[0]).cross(tp[2] - tp[0]);
            if nrm.len() < 1e-12 {
                continue;
            }
            faces.push(Poly { rings: vec![t.to_vec()], n: nrm.normalize() });
        }
    }
    let surface_faces = faces.len();
    // boundary edges of the surface: used once
    let mut uses: HashMap<(u32, u32), i32> = HashMap::new();
    for f in &faces {
        let rg = &f.rings[0];
        for k in 0..rg.len() {
            let (a, b) = (rg[k], rg[(k + 1) % rg.len()]);
            *uses.entry(if a < b { (a, b) } else { (b, a) }).or_insert(0) += 1;
        }
    }
    if let Some((e, c)) = uses.iter().find(|(_, c)| **c > 2 || **c < 1) {
        return Err(invalid(format!("facet edge {e:?} used {c} times")));
    }
    let axial = |v: u32| (weld.pts[v as usize] - s.o).dot(s.d) - s.from;
    let eps = 1e-6 * (1.0 + s.len);
    let mut next: [HashMap<u32, Vec<u32>>; 2] = [HashMap::new(), HashMap::new()];
    for f in &faces {
        let rg = &f.rings[0];
        for k in 0..rg.len() {
            let (a, b) = (rg[k], rg[(k + 1) % rg.len()]);
            let key = if a < b { (a, b) } else { (b, a) };
            if uses[&key] == 1 {
                let (za, zb) = (axial(a), axial(b));
                let side = if za.abs() < eps && zb.abs() < eps {
                    0
                } else if (za - s.len).abs() < eps && (zb - s.len).abs() < eps {
                    1
                } else {
                    return Err(invalid(format!("an open facet edge away from the band ends (axial {za:.4}, {zb:.4})")));
                };
                next[side].entry(a).or_default().push(b);
            }
        }
    }
    // envelope: a polygon round the axis, apothem above the lifted lands
    let e = (0.25 * s.depth).max(0.1);
    let kk = 24usize.max(s.count.min(96));
    let mut env: [Vec<u32>; 2] = [vec![], vec![]];
    for (side, z) in [0.0, s.len].into_iter().enumerate() {
        // (a frustum on a cone: the facets stand (lift) above the cone in proportion to the local radius)
        let rz = s.radius_at(z);
        let apothem = if cone { rz + (lift + e) * (rz / r) * sec } else { r + lift + e };
        let circ_r = apothem / (std::f64::consts::PI / kk as f64).cos();
        for k in 0..kk {
            let th = std::f64::consts::TAU * k as f64 / kk as f64;
            env[side].push(weld.add(s.o + s.d * (s.from + z) + (s.ex * th.cos() + ey * th.sin()) * circ_r));
        }
    }
    for k in 0..kk {
        let k2 = (k + 1) % kk;
        let q = [env[0][k], env[0][k2], env[1][k2], env[1][k]];
        let pts: Vec<Vec3> = q.iter().map(|&i| weld.pts[i as usize]).collect();
        faces.push(Poly { rings: vec![q.to_vec()], n: newell(&pts).normalize() });
    }
    // end walls: annulus between the envelope and the boundary loop of the surface
    for side in 0..2 {
        let nm = &next[side];
        let Some(&start) = nm.keys().min() else { return Err(invalid("the band has no facets at an end".into())) };
        let mut lp = vec![start];
        let mut cur = start;
        loop {
            let outs = &nm[&cur];
            if outs.len() != 1 {
                return Err(invalid("the end boundary of the facets branches".into()));
            }
            cur = outs[0];
            if cur == start {
                break;
            }
            lp.push(cur);
            if lp.len() > nm.len() + 1 {
                return Err(invalid("the end boundary of the facets does not close".into()));
            }
        }
        if lp.len() != nm.len() {
            return Err(invalid("the end boundary of the facets is in several pieces".into()));
        }
        let n = if side == 0 { s.d * -1.0 } else { s.d };
        let area = |rg: &[u32]| -> f64 { newell(&rg.iter().map(|&i| weld.pts[i as usize]).collect::<Vec<_>>()).dot(n) };
        let mut outer = env[side].clone();
        if area(&outer) < 0.0 {
            outer.reverse();
        }
        if area(&lp) > 0.0 {
            lp.reverse();
        }
        faces.push(Poly { rings: vec![outer, lp], n });
    }
    // topology
    let mut body = Body::new();
    let lump = body.add_lump();
    let shell = body.add_shell(lump);
    let mut verts: HashMap<u32, VertexId> = HashMap::new();
    let mut edges: HashMap<(u32, u32), ck_topo::body::EdgeId> = HashMap::new();
    for (fi, f) in faces.iter().enumerate() {
        let o = weld.pts[f.rings[0][0] as usize];
        let face = body.add_face(shell, Surface::plane(o, f.n), true, FaceName::other(id, &format!("K{fi}")));
        for ring in &f.rings {
            let lp = body.add_loop(face);
            for k in 0..ring.len() {
                let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
                let (lo, hi, rev) = if a < b { (a, b, false) } else { (b, a, true) };
                let eid = match edges.get(&(lo, hi)) {
                    Some(&e) => e,
                    None => {
                        let mut vid = |i: u32, body: &mut Body| -> VertexId { *verts.entry(i).or_insert_with(|| body.add_vertex(weld.pts[i as usize])) };
                        let (va, vb) = (vid(lo, &mut body), vid(hi, &mut body));
                        let (pa, pb) = (weld.pts[lo as usize], weld.pts[hi as usize]);
                        let e = body.add_edge(Curve::line_through(pa, pb), 0.0, pa.dist(pb), va, vb);
                        edges.insert((lo, hi), e);
                        e
                    }
                };
                body.add_coedge(lp, eid, rev, None);
            }
        }
    }
    let _ = surface_faces;
    let (_, vol) = ck_topo::orient::orient_body_volume(&mut body);
    if !(vol > 0.0) {
        return Err(invalid(format!("the tool has volume {vol}")));
    }
    if ck_topo::check::check_topology(&body, 1e-6).iter().any(|i| !matches!(i, ck_topo::check::Issue::VertexOffCurve(..))) {
        return Err(invalid("the facets do not close into a manifold solid".into()));
    }
    Ok(body)
}

pub fn exec_knurl_band(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let Some(before) = br.body.clone() else { return Err(crate::messages::no_body()) };
    let (spec, section) = parse(state, f)?;
    let tool = tool_with(&f.id, &spec, &section)?;
    br.combine(&tool, Combine::Cut, true)?;
    // (no volume integral of the result: with thousands of trimmed cylinder faces it costs about three times the boolean; the
    // boolean's own sanity check has judged the volume already)
    let fail = |br: &mut Brep, detail: &str| {
        br.body = Some(before.clone());
        Err(invalid(detail.to_string()))
    };
    let after = br.body.as_ref().unwrap();
    if ck_check::validate(after, 1e-6).len() > ck_check::validate(&before, 1e-6).len() {
        return fail(br, "the cut produced an invalid solid");
    }
    if after.num_lumps() != before.num_lumps() {
        return fail(br, "the cut split the body");
    }
    Ok(())
}
