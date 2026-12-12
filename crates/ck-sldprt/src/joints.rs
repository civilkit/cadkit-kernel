//! Mates to joints: the mates of one configuration ([`crate::mates`], their sides from [`crate::mate_sides`]) turned into
//! joints of the kinds the kernel's connector mates have (`fastened`, `revolute`, `slider`, `cylindrical`, `planar`), one
//! joint per pair of rigid bodies, each mate either converted or skipped with a reason. Pure math, no kernel.
//!
//! The assembly as saved is the solved state, so a joint must hold where the file places the components. Nothing is
//! converted on the file's word alone:
//!
//! 1. Each side's component is the one the component tree places where the side's stored placement says (rotation within
//!    1e-6, translation within 1e-3 mm), inside the top-level component the side's second placement names; a side without a
//!    placement, on no component, or on several that its name does not tell apart is refused. The side's name, when the
//!    file has one, must agree.
//! 2. The two sides' geometry (top assembly coordinates) must satisfy the mate ([`TOL_DIST`], [`TOL_ANGLE`]): a mate that does
//!    not hold where the file places the components (stale, suppressed in a way the flags do not show, misread) is dropped.
//! 3. A mate is a set of constraint rows on the relative motion of its two bodies (a "force" along a direction at a point, or
//!    a "moment" about a direction). The rows of all mates of a pair give the free motions (the null space); a kernel joint
//!    kind is taken only when the free motions are exactly one of its kinds' (a turn about a line: revolute; a slide: slider;
//!    a turn and a slide along one axis: cylindrical; a turn about a normal and the two slides across it: planar; none:
//!    fastened). Anything else (a ball, a pin in a slot, a screw, more freedom) skips the pair's mates with the reason.
//! 4. The joint's own rows, written from its kind and frame by separate code, must span exactly the mates' rows.
//! 5. A pair's joint must stand for all of the pair's mates: when a skipped mate (any kind, unless suppressed) may join the
//!    same two bodies, or its sides cannot be told, the pair's mates are skipped too, since a joint without it would leave
//!    the bodies freer than the assembly does.
//!
//! Mate kinds converted: coincident (plane-plane, line-line, line-plane, point-plane, point-line, point-point), concentric
//! (between axes or lines), distance (plane-plane, the stored separation), parallel, perpendicular, angle (directions; angle
//! at the stored value). The distance and angle values themselves are not decoded: the stored geometry gives them.
//! Skipped with a reason: tangent, symmetric, width, coordinate, slot, unknown classes, and the geometry pairs above leave out
//! (a coincident mate between two axes or an axis and a plane, where a circle cannot be told from a cylinder's axis).

use crate::asm::{AsmComponent, AsmTree};
use crate::mate_sides::{Side, SideGeom, UNSET};
use crate::mates::{Mate, MateList};
use std::collections::{BTreeMap, BTreeSet};

/// Distance tolerance (mm) of the checks.
pub const TOL_DIST: f64 = 1e-3;
/// Angle tolerance (radians) of the checks.
pub const TOL_ANGLE: f64 = 1e-6;
/// Placement match: rotation entries and translation (mm).
const TOL_ROT: f64 = 1e-6;
const TOL_POS: f64 = 1e-3;

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V3) -> Option<V3> {
    let l = norm(a);
    if l > 1e-12 && l.is_finite() {
        Some(scale(a, 1.0 / l))
    } else {
        None
    }
}
/// A unit vector at right angles to `a` (a unit vector).
fn across(a: V3) -> V3 {
    let t = if a[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    unit(cross(a, t)).unwrap_or([0.0, 0.0, 1.0])
}
/// Sine of the angle between two unit directions, either sense.
fn sin_between(a: V3, b: V3) -> f64 {
    norm(cross(a, b))
}

/// A frame: origin and three unit axes, mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame3 {
    pub o: V3,
    pub x: V3,
    pub y: V3,
    pub z: V3,
}

impl Frame3 {
    fn from_oz(o: V3, z: V3) -> Frame3 {
        let x = across(z);
        let y = cross(z, x);
        Frame3 { o, x, y, z }
    }
}

/// `m` (4x4 row-major, column vectors) applied to a point and to a direction.
fn apply(m: &[f64; 16], p: V3) -> V3 {
    [m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3], m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7], m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]]
}
fn apply_dir(m: &[f64; 16], v: V3) -> V3 {
    [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[4] * v[0] + m[5] * v[1] + m[6] * v[2], m[8] * v[0] + m[9] * v[1] + m[10] * v[2]]
}

/// Inverse of a rigid placement (rotation and translation).
pub fn rigid_inverse(m: &[f64; 16]) -> [f64; 16] {
    let mut r = [0.0; 16];
    for i in 0..3 {
        for j in 0..3 {
            r[i * 4 + j] = m[j * 4 + i];
        }
    }
    let t = [m[3], m[7], m[11]];
    for i in 0..3 {
        r[i * 4 + 3] = -(r[i * 4] * t[0] + r[i * 4 + 1] * t[1] + r[i * 4 + 2] * t[2]);
    }
    r[15] = 1.0;
    r
}

/// A frame placed by `m`.
pub fn frame_by(m: &[f64; 16], f: &Frame3) -> Frame3 {
    Frame3 { o: apply(m, f.o), x: apply_dir(m, f.x), y: apply_dir(m, f.y), z: apply_dir(m, f.z) }
}

/// The kernel's connector joint kinds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointKind {
    Fastened,
    Revolute,
    Slider,
    Cylindrical,
    Planar,
}

impl JointKind {
    pub fn name(self) -> &'static str {
        match self {
            JointKind::Fastened => "fastened",
            JointKind::Revolute => "revolute",
            JointKind::Slider => "slider",
            JointKind::Cylindrical => "cylindrical",
            JointKind::Planar => "planar",
        }
    }
}

/// One joint between two rigid bodies.
#[derive(Debug, Clone, PartialEq)]
pub struct JointSpec {
    pub kind: JointKind,
    /// The bodies (as the caller names them), `a` before `b` in name order.
    pub a: String,
    pub b: String,
    /// The joint frame in the top assembly (mm), and in each body's own coordinates (the same frame at the stored placement).
    pub frame: Frame3,
    pub local_a: Frame3,
    pub local_b: Frame3,
    /// Indices (into the list's mates) of the mates it stands for.
    pub mates: Vec<usize>,
}

/// What became of one mate.
#[derive(Debug, Clone, PartialEq)]
pub struct MateOutcome {
    /// `Some(index into joints)` when converted.
    pub joint: Option<usize>,
    /// Why it was not converted.
    pub reason: Option<String>,
    /// The tree paths of its two sides' components, once found.
    pub components: Option<(String, String)>,
    /// The mate's residual at the stored placement: (distance mm, angle radians), once its geometry was read.
    pub residual: Option<(f64, f64)>,
}

/// The result for one mate list.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Conversion {
    pub joints: Vec<JointSpec>,
    /// One per mate of the list, same order.
    pub outcomes: Vec<MateOutcome>,
}

/// A rigid body a component belongs to, as the caller places it: `(body name, the body's world placement)`.
pub type BodyOf<'a> = &'a dyn Fn(&str) -> Result<(String, [f64; 16]), String>;

/// One constraint row on a twist `(w, v)`, `v` the velocity at the reference point: `rw . w + rv . v = 0`.
type Row = [f64; 6];

/// "No velocity along `n` at `p`" (p relative to the reference point).
fn force(p: V3, n: V3) -> Row {
    let m = cross(p, n);
    [m[0], m[1], m[2], n[0], n[1], n[2]]
}
/// "No turn about `u`".
fn moment(u: V3) -> Row {
    [u[0], u[1], u[2], 0.0, 0.0, 0.0]
}

/// A mate's geometry, rows and the points / directions used to place frames.
struct Held {
    /// Constraint rows, points absolute (shifted to the pair's reference point later).
    rows: Vec<(Option<V3>, V3, bool)>,
    /// Residual (mm, rad).
    residual: (f64, f64),
    /// A point and a direction on the mate's geometry (frame hints).
    point: V3,
    dir: V3,
}

/// Directions of a geometry (plane normal, axis / line direction), when it has one.
fn dir_of(g: &SideGeom) -> Option<V3> {
    match *g {
        SideGeom::Plane { normal, .. } => Some(normal),
        SideGeom::Axis { direction, .. } | SideGeom::Line { direction, .. } => Some(direction),
        SideGeom::Point { .. } => None,
    }
}

fn point_of(g: &SideGeom) -> V3 {
    match *g {
        SideGeom::Plane { point, .. } | SideGeom::Axis { point, .. } | SideGeom::Line { point, .. } | SideGeom::Point { point } => point,
    }
}

fn gname(g: &SideGeom) -> &'static str {
    match g {
        SideGeom::Plane { .. } => "plane",
        SideGeom::Axis { .. } => "axis",
        SideGeom::Line { .. } => "line",
        SideGeom::Point { .. } => "point",
    }
}

/// Distance of `q` from the line through `p` along unit `d`.
fn off_line(q: V3, p: V3, d: V3) -> f64 {
    norm(cross(sub(q, p), d))
}

/// Rows for "the line (p, d) of one side lies on the line (q, e) of the other" (collinear).
fn collinear(p: V3, d: V3, q: V3, e: V3) -> Held {
    let (u, v) = (across(d), cross(d, across(d)));
    Held {
        rows: vec![(Some(p), u, false), (Some(p), v, false), (None, u, true), (None, v, true)],
        residual: (off_line(q, p, d), sin_between(d, e)),
        point: p,
        dir: d,
    }
}

/// The rows and residual of a mate between two geometries, or why there are none.
fn held(kind: &str, a: &SideGeom, b: &SideGeom) -> Result<Held, String> {
    use SideGeom::*;
    let no = || Err(format!("a {kind} mate between a {} and a {} has no joint counterpart here", gname(a), gname(b)));
    match kind {
        "coincident" | "distance" => match (a, b) {
            (Plane { point: p, normal: n }, Plane { point: q, normal: m }) => {
                let (u, v) = (across(*n), cross(*n, across(*n)));
                let gap = dot(sub(*q, *p), *n).abs();
                // a distance mate holds at any gap (its value is the stored one); a coincident mate at none
                let d = if kind == "distance" { 0.0 } else { gap };
                Ok(Held { rows: vec![(Some(*p), *n, false), (None, u, true), (None, v, true)], residual: (d, sin_between(*n, *m)), point: *p, dir: *n })
            }
            _ if kind == "distance" => no(),
            (Line { point: p, direction: d }, Line { point: q, direction: e }) => Ok(collinear(*p, *d, *q, *e)),
            (Line { point: p, direction: d }, Plane { point: q, normal: n }) | (Plane { point: q, normal: n }, Line { point: p, direction: d }) => {
                let w = unit(cross(*n, *d)).unwrap_or(across(*n));
                Ok(Held { rows: vec![(Some(*p), *n, false), (None, w, true)], residual: (dot(sub(*p, *q), *n).abs(), dot(*d, *n).abs()), point: *p, dir: *d })
            }
            (Point { point: p }, Plane { point: q, normal: n }) | (Plane { point: q, normal: n }, Point { point: p }) => Ok(Held { rows: vec![(Some(*p), *n, false)], residual: (dot(sub(*p, *q), *n).abs(), 0.0), point: *p, dir: *n }),
            (Point { point: p }, Line { point: q, direction: d }) | (Line { point: q, direction: d }, Point { point: p }) => {
                let (u, v) = (across(*d), cross(*d, across(*d)));
                Ok(Held { rows: vec![(Some(*p), u, false), (Some(*p), v, false)], residual: (off_line(*p, *q, *d), 0.0), point: *p, dir: *d })
            }
            (Point { point: p }, Point { point: q }) => Ok(Held { rows: vec![(Some(*p), [1.0, 0.0, 0.0], false), (Some(*p), [0.0, 1.0, 0.0], false), (Some(*p), [0.0, 0.0, 1.0], false)], residual: (norm(sub(*p, *q)), 0.0), point: *p, dir: [0.0, 0.0, 1.0] }),
            _ => Err(format!("a {kind} mate between a {} and a {} is not converted (a circle cannot be told from a cylinder's axis)", gname(a), gname(b))),
        },
        "concentric" => match (a, b) {
            (Axis { point: p, direction: d, .. } | Line { point: p, direction: d }, Axis { point: q, direction: e, .. } | Line { point: q, direction: e }) => Ok(collinear(*p, *d, *q, *e)),
            _ => no(),
        },
        "parallel" | "perpendicular" | "angle" => {
            let (Some(d), Some(e)) = (dir_of(a), dir_of(b)) else { return no() };
            let s = sin_between(d, e);
            match kind {
                "parallel" => {
                    let (u, v) = (across(d), cross(d, across(d)));
                    Ok(Held { rows: vec![(None, u, true), (None, v, true)], residual: (0.0, s), point: point_of(a), dir: d })
                }
                _ => {
                    if s < 1e-3 {
                        return Err(format!("an {kind} mate between directions that are parallel at the stored placement is not converted"));
                    }
                    let w = scale(cross(d, e), 1.0 / s);
                    // perpendicular: the cosine must be 0; angle: the stored angle is the value
                    let res = if kind == "perpendicular" { dot(d, e).abs() } else { 0.0 };
                    Ok(Held { rows: vec![(None, w, true)], residual: (0.0, res), point: point_of(a), dir: d })
                }
            }
        }
        _ => Err(format!("a {kind} mate has no joint counterpart")),
    }
}

fn close_placement(a: &[f64; 16], b: &[f64; 16]) -> bool {
    (0..3).all(|r| (0..3).all(|c| (a[r * 4 + c] - b[r * 4 + c]).abs() <= TOL_ROT) && (a[r * 4 + 3] - b[r * 4 + 3]).abs() <= TOL_POS)
}

/// Whether a side's name can name the component at `path` (`Sub-1/Part-2`): every instance name of the path is one of the
/// name's `@` / `/` separated parts. Both spellings seen are accepted (`Part-2@Top/Sub-1`, our samples' operands, and
/// `Sub-1@Top/Part-2@Sub`, Mitcad's description of side names).
fn name_fits(name: &str, path: &str) -> bool {
    let tokens: Vec<&str> = name.split(['@', '/']).collect();
    path.split('/').all(|inst| tokens.contains(&inst))
}

/// World placements (mm) and suppressed flags of every component, by tree path.
fn worlds(tree: &AsmTree) -> Vec<(String, [f64; 16], bool)> {
    fn mul(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
        let mut m = [0.0; 16];
        for r in 0..4 {
            for c in 0..4 {
                m[r * 4 + c] = (0..4).map(|k| a[r * 4 + k] * b[k * 4 + c]).sum();
            }
        }
        m
    }
    fn go(c: &[AsmComponent], parent: &[f64; 16], path: &str, sup: bool, out: &mut Vec<(String, [f64; 16], bool)>) {
        for x in c {
            let p = if path.is_empty() { x.name.clone() } else { format!("{path}/{}", x.name) };
            let w = mul(parent, &x.transform);
            out.push((p.clone(), w, sup || x.suppressed));
            go(&x.children, &w, &p, sup || x.suppressed, out);
        }
    }
    let id = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    let mut out = vec![];
    go(&tree.components, &id, "", false, &mut out);
    out
}

/// The component a side is on, or why it cannot be told.
fn side_component(s: &Side, operands: &[String], comps: &[(String, [f64; 16], bool)], leaves: &[bool]) -> Result<String, String> {
    let v = s.version;
    let Some(pl) = s.placement else { return Err(format!("a side record has no stored placement (version {v}): its component cannot be confirmed")) };
    // the second stored placement is the top-level component's (the sub-assembly the component is in, or itself)
    let top_fits = |i: usize| -> bool {
        let Some(top) = s.top_placement else { return true };
        let first = comps[i].0.split('/').next().unwrap_or("");
        comps.iter().find(|c| c.0 == first).map_or(false, |c| close_placement(&c.1, &top))
    };
    let at_own: Vec<usize> = (0..comps.len()).filter(|&i| leaves[i] && close_placement(&comps[i].1, &pl)).collect();
    if at_own.is_empty() {
        return Err("no component of the tree is at a side's stored placement (the mate is out of date with the tree)".to_string());
    }
    let at: Vec<usize> = at_own.iter().copied().filter(|&i| top_fits(i)).collect();
    if at.is_empty() {
        return Err("no component at a side's stored placement belongs to a top-level component at the side's second stored placement".to_string());
    }
    let pick: Vec<usize> = if at.len() == 1 {
        at
    } else {
        let by_name: Vec<usize> = at.iter().copied().filter(|&i| s.name.as_deref().map_or(false, |n| name_fits(n, &comps[i].0))).collect();
        if by_name.len() == 1 {
            by_name
        } else {
            let by_op: Vec<usize> = at.iter().copied().filter(|&i| operands.iter().any(|o| *o == comps[i].0)).collect();
            if by_op.len() == 1 {
                by_op
            } else {
                return Err(format!("{} components are at a side's stored placement and its names do not single one out", at.len()));
            }
        }
    };
    let i = pick[0];
    if let Some(n) = &s.name {
        if !name_fits(n, &comps[i].0) && n.contains('@') {
            return Err(format!("a side's name `{n}` does not name `{}`, the component at its stored placement", comps[i].0));
        }
    }
    if comps[i].2 {
        return Err(format!("a side is on `{}`, which is suppressed", comps[i].0));
    }
    Ok(comps[i].0.clone())
}

/// Symmetric eigen decomposition of a 6x6 matrix (Jacobi): eigenvalues and eigenvectors (columns).
fn eigen6(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut v = [[0.0; 6]; 6];
    for (i, r) in v.iter_mut().enumerate() {
        r[i] = 1.0;
    }
    for _ in 0..100 {
        let mut off = 0.0;
        for i in 0..6 {
            for j in i + 1..6 {
                off += a[i][j] * a[i][j];
            }
        }
        if off < 1e-30 {
            break;
        }
        for p in 0..6 {
            for q in p + 1..6 {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..6 {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..6 {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for k in 0..6 {
                    let (vkp, vkq) = (v[k][p], v[k][q]);
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    let mut e = [0.0; 6];
    for (i, x) in e.iter_mut().enumerate() {
        *x = a[i][i];
    }
    (e, v)
}

/// Null space of rows (6 columns): a basis (unit vectors), with relative tolerance.
fn null_space(rows: &[Row]) -> Vec<Row> {
    let mut g = [[0.0; 6]; 6];
    for r in rows {
        for i in 0..6 {
            for j in 0..6 {
                g[i][j] += r[i] * r[j];
            }
        }
    }
    let (e, v) = eigen6(g);
    let top = e.iter().cloned().fold(0.0, f64::max).max(1.0);
    (0..6).filter(|&k| e[k] < 1e-10 * top).map(|k| [v[0][k], v[1][k], v[2][k], v[3][k], v[4][k], v[5][k]]).collect()
}

fn rank(rows: &[Row]) -> usize {
    6 - null_space(rows).len()
}

/// The rows a joint of `kind` at frame `f` puts on the relative motion, written from the kind (point relative to `c`, turns
/// scaled by `l`), independently of the classification.
fn joint_rows(kind: JointKind, f: &Frame3, c: V3, l: f64) -> Vec<Row> {
    let o = sub(f.o, c);
    let fo = |n: V3| sc(force(o, n), l);
    let mo = |u: V3| sc(moment(u), l);
    match kind {
        JointKind::Fastened => vec![fo(f.x), fo(f.y), fo(f.z), mo(f.x), mo(f.y), mo(f.z)],
        JointKind::Revolute => vec![fo(f.x), fo(f.y), fo(f.z), mo(f.x), mo(f.y)],
        JointKind::Slider => vec![fo(f.x), fo(f.y), mo(f.x), mo(f.y), mo(f.z)],
        JointKind::Cylindrical => vec![fo(f.x), fo(f.y), mo(f.x), mo(f.y)],
        JointKind::Planar => vec![fo(f.z), mo(f.x), mo(f.y)],
    }
}

/// A row with its turn part scaled to a twist whose turn is multiplied by `l` (so lengths and turns weigh alike).
fn sc(r: Row, l: f64) -> Row {
    [r[0] / l, r[1] / l, r[2] / l, r[3], r[4], r[5]]
}

/// Classify the free motions of a pair. `null` in scaled twist coordinates (turn * l); `c` the reference point.
fn classify(null: &[Row], c: V3, l: f64, hint: (V3, V3)) -> Result<(JointKind, Frame3), String> {
    let w = |t: &Row| [t[0] / l, t[1] / l, t[2] / l];
    let v = |t: &Row| [t[3], t[4], t[5]];
    // the combinations of the free motions that do not turn: null space of the 3 x n matrix of turns
    let turns_free = |ts: &[Row]| -> Vec<Vec<f64>> {
        let n = ts.len();
        let mut g = vec![vec![0.0; n]; n];
        for i in 0..n {
            for j in 0..n {
                g[i][j] = dot(w(&ts[i]), w(&ts[j])) * l * l;
            }
        }
        let mut m = [[0.0; 6]; 6];
        for i in 0..n {
            for j in 0..n {
                m[i][j] = g[i][j];
            }
        }
        for (i, r) in m.iter_mut().enumerate().skip(n) {
            r[i] = 1.0;
        }
        let (e, vec) = eigen6(m);
        (0..n).filter(|&k| e[k] < 1e-10 && (0..n).any(|i| vec[i][k].abs() > 1e-9)).map(|k| (0..n).map(|i| vec[i][k]).collect()).collect()
    };
    let comb = |coef: &[f64]| -> Row {
        let mut r = [0.0; 6];
        for (k, t) in null.iter().enumerate() {
            for i in 0..6 {
                r[i] += coef[k] * t[i];
            }
        }
        r
    };
    // the axis point of a turn (w, v at c): c + w x v / |w|^2
    let axis_point = |t: &Row| add(c, scale(cross(w(t), v(t)), 1.0 / dot(w(t), w(t))));
    match null.len() {
        0 => Ok((JointKind::Fastened, Frame3::from_oz(hint.0, hint.1))),
        1 => {
            let t = &null[0];
            if norm(w(t)) * l < 1e-6 {
                let d = unit(v(t)).ok_or("a free motion of zero size")?;
                Ok((JointKind::Slider, Frame3::from_oz(hint.0, d)))
            } else {
                let wt = w(t);
                let pitch = dot(wt, v(t)) / dot(wt, wt);
                if pitch.abs() > TOL_DIST {
                    return Err("the mates leave a screw motion (a turn with a slide along it)".to_string());
                }
                let d = unit(wt).ok_or("a free motion of zero size")?;
                let p = axis_point(t);
                // the origin: the point of the axis nearest the hint
                let o = add(p, scale(d, dot(sub(hint.0, p), d)));
                Ok((JointKind::Revolute, Frame3::from_oz(o, d)))
            }
        }
        2 | 3 => {
            let tf = turns_free(null);
            let want = if null.len() == 2 { 1 } else { 2 };
            if tf.len() != want {
                return Err(format!("the mates leave {} free motions that are not a cylindrical or planar joint's ({} of them slides)", null.len(), tf.len()));
            }
            let slides: Vec<V3> = tf.iter().map(|c| v(&comb(c))).collect();
            // the turning motion: the combination orthogonal (in coefficients) to the slides
            let n = null.len();
            let mut coef = vec![0.0; n];
            'pick: for k in 0..n {
                let mut e = vec![0.0; n];
                e[k] = 1.0;
                for s in &tf {
                    let d: f64 = e.iter().zip(s.iter()).map(|(a, b)| a * b).sum();
                    for i in 0..n {
                        e[i] -= d * s[i];
                    }
                }
                if e.iter().map(|x| x * x).sum::<f64>() > 1e-6 {
                    coef = e;
                    break 'pick;
                }
            }
            let t = comb(&coef);
            let wt = unit(w(&t)).ok_or("the mates leave slides only")?;
            if n == 2 {
                let d = unit(slides[0]).ok_or("a free slide of zero size")?;
                if sin_between(wt, d) > TOL_ANGLE * 10.0 {
                    return Err("the mates leave a turn and a slide that are not along one axis (a pin in a slot)".to_string());
                }
                let p = axis_point(&t);
                let o = add(p, scale(d, dot(sub(hint.0, p), d)));
                Ok((JointKind::Cylindrical, Frame3::from_oz(o, d)))
            } else {
                let nrm = unit(cross(slides[0], slides[1])).ok_or("two free slides along one line")?;
                if sin_between(wt, nrm) > TOL_ANGLE * 10.0 {
                    return Err("the mates leave two slides and a turn that is not about their plane's normal".to_string());
                }
                Ok((JointKind::Planar, Frame3::from_oz(hint.0, nrm)))
            }
        }
        k => Err(format!("the mates leave {k} free motions: no joint kind has that many")),
    }
}

/// The mate kinds this module converts (others are skipped with a reason).
pub fn converts_kind(kind: &str) -> bool {
    matches!(kind, "coincident" | "concentric" | "distance" | "parallel" | "perpendicular" | "angle")
}

/// Convert the mates of `list` against `tree`. `body_of` gives, for a component path, the rigid body it belongs to and that
/// body's world placement, or why it has none (its part was not supplied, ...).
pub fn convert(tree: &AsmTree, list: &MateList, body_of: BodyOf) -> Conversion {
    let comps = worlds(tree);
    let leaves: Vec<bool> = {
        fn mark(c: &[AsmComponent], out: &mut Vec<bool>) {
            for x in c {
                out.push(x.children.is_empty());
                mark(&x.children, out);
            }
        }
        let mut v = vec![];
        mark(&tree.components, &mut v);
        v
    };
    let mut outcomes: Vec<MateOutcome> = vec![];
    // accepted mates by body pair: (mate index, rows, hint)
    let mut pairs: BTreeMap<(String, String), Vec<(usize, Held)>> = BTreeMap::new();
    for (mi, m) in list.mates.iter().enumerate() {
        let mut out = MateOutcome { joint: None, reason: None, components: None, residual: None };
        match accept(m, &comps, &leaves, body_of) {
            Ok((ca, cb, ba, bb, h)) => {
                out.components = Some((ca, cb));
                out.residual = Some(h.residual);
                let key = if ba <= bb { (ba, bb) } else { (bb, ba) };
                pairs.entry(key).or_default().push((mi, h));
            }
            Err((why, comps_found, residual)) => {
                out.reason = Some(why);
                out.components = comps_found;
                out.residual = residual;
            }
        }
        outcomes.push(out);
    }
    // the bodies each skipped mate may join (`None`: not known), to keep a pair's joint from leaving out one of its mates
    let skipped: Vec<(usize, Vec<Option<BTreeSet<String>>>)> = list
        .mates
        .iter()
        .enumerate()
        .filter(|(mi, m)| outcomes[*mi].reason.is_some() && !m.suppressed)
        .map(|(mi, m)| (mi, mate_bodies(m, &comps, &leaves, body_of)))
        .collect();
    let mut joints = vec![];
    for ((ba, bb), ms) in pairs {
        let may = |set: &Option<BTreeSet<String>>, b: &str| set.as_ref().map_or(true, |x| x.contains(b));
        let joins = |sides: &[Option<BTreeSet<String>>]| (0..sides.len()).any(|i| (0..sides.len()).any(|j| i != j && may(&sides[i], &ba) && may(&sides[j], &bb)));
        if let Some((mi, _)) = skipped.iter().find(|(_, sides)| joins(sides)) {
            let o = &list.mates[*mi];
            let why = format!(
                "the {} mate `{}` (skipped: {}) may also hold `{ba}` to `{bb}`: a joint without it would leave the pair freer than the assembly; not converted",
                o.kind,
                o.name,
                outcomes[*mi].reason.clone().unwrap_or_default()
            );
            for (i, _) in &ms {
                outcomes[*i].reason = Some(why.clone());
            }
            continue;
        }
        match joint_of(&ba, &bb, &ms, body_of) {
            Ok(j) => {
                for (mi, _) in &ms {
                    outcomes[*mi].joint = Some(joints.len());
                }
                joints.push(j);
            }
            Err(why) => {
                for (mi, _) in &ms {
                    outcomes[*mi].reason = Some(format!("{why} (between `{ba}` and `{bb}`)"));
                }
            }
        }
    }
    Conversion { joints, outcomes }
}

/// The bodies each side of a mate may be on (`None`: not known): the leaves at a side's stored placement, or those its name
/// fits. A mate's own sides (two, or three for a symmetric mate), else the names its record carries; one side found means
/// the other is not known, none found and no names means neither is.
fn mate_bodies(m: &Mate, comps: &[(String, [f64; 16], bool)], leaves: &[bool], body_of: BodyOf) -> Vec<Option<BTreeSet<String>>> {
    let by_name = |n: &str| -> BTreeSet<String> { (0..comps.len()).filter(|&i| leaves[i] && !comps[i].2 && name_fits(n, &comps[i].0)).filter_map(|i| body_of(&comps[i].0).ok().map(|b| b.0)).collect() };
    let own: Vec<&Side> = m.sides.iter().filter(|s| s.mate == m.id && s.mate != UNSET).collect();
    if own.is_empty() {
        let mut names: Vec<&str> = m.sides.iter().filter_map(|s| s.name.as_deref()).filter(|n| n.contains('@')).collect();
        names.dedup();
        return if names.len() >= 2 { names.iter().map(|n| Some(by_name(n))).collect() } else { vec![None, None] };
    }
    let one = |s: &Side| -> Option<BTreeSet<String>> {
        if let Some(pl) = s.placement {
            Some((0..comps.len()).filter(|&i| leaves[i] && !comps[i].2 && close_placement(&comps[i].1, &pl)).filter_map(|i| body_of(&comps[i].0).ok().map(|b| b.0)).collect())
        } else {
            s.name.as_deref().filter(|n| n.contains('@')).map(by_name)
        }
    };
    let mut out: Vec<Option<BTreeSet<String>>> = own.iter().map(|s| one(s)).collect();
    if out.len() == 1 {
        out.push(None);
    }
    out
}

type Accepted = (String, String, String, String, Held);
type Refused = (String, Option<(String, String)>, Option<(f64, f64)>);

fn accept(m: &Mate, comps: &[(String, [f64; 16], bool)], leaves: &[bool], body_of: BodyOf) -> Result<Accepted, Refused> {
    let r = |s: String| -> Refused { (s, None, None) };
    if m.suppressed {
        return Err(r("suppressed in this configuration".to_string()));
    }
    if !converts_kind(m.kind) {
        return Err(r(format!("a {} mate has no joint counterpart", m.kind)));
    }
    let own: Vec<&Side> = m.sides.iter().filter(|s| s.mate == m.id && s.mate != UNSET).collect();
    if own.len() != 2 {
        let versions: Vec<String> = {
            let mut v: Vec<u32> = m.sides.iter().map(|s| s.version).collect();
            v.sort_unstable();
            v.dedup();
            v.iter().map(|x| x.to_string()).collect()
        };
        let vs = if versions.is_empty() { String::new() } else { format!(" (version {})", versions.join(", ")) };
        return Err(r(if m.sides.is_empty() {
            "no side records were found in the mate's record (the layout of its sides is not known here)".to_string()
        } else {
            format!("{} side record(s) carry the mate's number, 2 are needed; {} found in its record{vs}", own.len(), m.sides.len())
        }));
    }
    let operands: Vec<String> = m.operands.iter().filter_map(|o| o.component.clone()).collect();
    let mut found = vec![];
    for s in &own {
        let g = s.geometry.clone().map_err(r)?;
        // newer files name each side in a record without a placement (-12345) earlier in the mate, with the same geometry
        let mut s = (*s).clone();
        if s.name.is_none() {
            let mut names: Vec<&str> = m.sides.iter().filter(|u| u.mate == UNSET && u.placement.is_none() && u.geometry.as_ref().ok() == Some(&g)).filter_map(|u| u.name.as_deref()).collect();
            names.dedup();
            if names.len() == 1 {
                s.name = Some(names[0].to_string());
            }
        }
        let c = side_component(&s, &operands, comps, leaves).map_err(r)?;
        found.push((c, g));
    }
    let (ca, ga) = found[0].clone();
    let (cb, gb) = found[1].clone();
    let names = Some((ca.clone(), cb.clone()));
    if ca == cb {
        return Err(("both sides are on one component".to_string(), names, None));
    }
    let h = held(m.kind, &ga, &gb).map_err(|e| (e, names.clone(), None))?;
    if h.residual.0 > TOL_DIST || h.residual.1 > TOL_ANGLE {
        return Err((format!("does not hold at the stored placement (off by {:.3e} mm, {:.3e} rad)", h.residual.0, h.residual.1), names, Some(h.residual)));
    }
    let (ba, _) = body_of(&ca).map_err(|e| (e, names.clone(), Some(h.residual)))?;
    let (bb, _) = body_of(&cb).map_err(|e| (e, names.clone(), Some(h.residual)))?;
    if ba == bb {
        return Err((format!("both sides are on one rigid body (`{ba}`)"), names, Some(h.residual)));
    }
    Ok((ca, cb, ba, bb, h))
}

fn joint_of(ba: &str, bb: &str, ms: &[(usize, Held)], body_of: BodyOf) -> Result<JointSpec, String> {
    let pts: Vec<V3> = ms.iter().flat_map(|(_, h)| h.rows.iter().filter_map(|r| r.0)).chain(ms.iter().map(|(_, h)| h.point)).collect();
    let c = scale(pts.iter().fold([0.0; 3], |a, p| add(a, *p)), 1.0 / pts.len().max(1) as f64);
    let l = 1.0 + pts.iter().map(|p| norm(sub(*p, c))).fold(0.0, f64::max);
    let rows: Vec<Row> = ms
        .iter()
        .flat_map(|(_, h)| h.rows.iter().map(|(p, n, turn)| if *turn { sc(moment(*n), l) } else { sc(force(sub(p.unwrap_or(c), c), *n), l) }))
        .collect();
    let null = null_space(&rows);
    let hint = (ms[0].1.point, ms[0].1.dir);
    let (kind, frame) = classify(&null, c, l, hint)?;
    // the independent check: the joint's own rows span exactly the mates' rows
    let jr = joint_rows(kind, &frame, c, l);
    let (r1, r2) = (rank(&rows), rank(&jr));
    let both: Vec<Row> = rows.iter().chain(jr.iter()).cloned().collect();
    if r1 != r2 || rank(&both) != r1 {
        return Err(format!("the {} joint found does not reproduce the mates' constraints (rank {r1} against {r2}); not converted", kind.name()));
    }
    let (_, wa) = body_of(ba)?;
    let (_, wb) = body_of(bb)?;
    let local_a = frame_by(&rigid_inverse(&wa), &frame);
    let local_b = frame_by(&rigid_inverse(&wb), &frame);
    Ok(JointSpec { kind, a: ba.to_string(), b: bb.to_string(), frame, local_a, local_b, mates: ms.iter().map(|m| m.0).collect() })
}

/// The residual of a connector joint between two frames placed in the world (`fa` on body a, `fb` on body b): the largest
/// position error (mm) and direction error (sine) of the conditions the kernel's connector joint of `kind` puts on them.
/// Used to check a converted joint at the stored placements; the kernel's own check is `ck_model` `connector_joint_residual`.
pub fn joint_residual(kind: JointKind, fa: &Frame3, fb: &Frame3) -> (f64, f64) {
    let d = sub(fa.o, fb.o);
    let along = |n: V3| dot(d, n).abs();
    let zs = norm(sub(fa.z, fb.z));
    let xs = norm(sub(fa.x, fb.x));
    match kind {
        JointKind::Fastened => (norm(d), zs.max(xs)),
        JointKind::Revolute => (norm(d), zs),
        JointKind::Slider => (along(fb.x).max(along(fb.y)), zs.max(xs)),
        JointKind::Cylindrical => (along(fb.x).max(along(fb.y)), zs),
        JointKind::Planar => (along(fb.z), zs),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mate_sides::{write_side, write_side_in, SideGeomM};
    use crate::mates::parse_list;

    const ID: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

    /// `swTransform` order (metres): rotation rows, translation.
    fn sw(rot: [f64; 9], t: [f64; 3]) -> [f64; 16] {
        [rot[0], rot[1], rot[2], 0.0, rot[3], rot[4], rot[5], 0.0, rot[6], rot[7], rot[8], 0.0, t[0], t[1], t[2], 1.0]
    }

    fn comp(name: &str, sw16: [f64; 16]) -> AsmComponent {
        AsmComponent { name: name.into(), model: name.into(), part: Some(format!("{name}.SLDPRT")), kind: Some("part"), configuration: String::new(), transform: crate::mate_sides::to_mm(&sw16), suppressed: false, hidden: false, virtual_component: false, exclude_from_bom: false, flexible: false, bbox: None, children: vec![] }
    }

    fn tree(c: Vec<AsmComponent>) -> AsmTree {
        AsmTree { name: "TOP".into(), configurations: vec![], configuration: String::new(), count: c.len(), components: c, notes: vec![] }
    }

    fn cstr(s: &str) -> Vec<u8> {
        let mut v = vec![0xff, 0xfe, 0xff, s.chars().count() as u8];
        for u in s.encode_utf16() {
            v.extend_from_slice(&u.to_le_bytes());
        }
        v
    }

    /// A mate record (as `mates` reads them) followed by its sides.
    fn mate(out: &mut Vec<u8>, class: &str, name: &str, id: u32, sides: &[([f64; 16], SideGeomM, Option<&str>)]) {
        out.extend_from_slice(&[0xff, 0xff, 1, 0]);
        out.extend_from_slice(&(class.len() as u16).to_le_bytes());
        out.extend_from_slice(class.as_bytes());
        out.extend_from_slice(&[0x20, 0x80]);
        out.extend(cstr(name));
        out.extend_from_slice(&[0, 1, 0, 0, 0, 0, 0]);
        out.extend_from_slice(&((id << 8) | 0xc0).to_le_bytes());
        out.extend_from_slice(&[0; 5]);
        out.extend_from_slice(&[0xff, 0xfe, 0xff]);
        out.extend_from_slice(&[0; 22]);
        for (k, (pl, g, nm)) in sides.iter().enumerate() {
            if let Some(n) = nm {
                out.extend(cstr(n));
            }
            write_side(out, pl, id, k as u32, 7000, g);
        }
        out.extend_from_slice(&[0; 6]);
    }

    fn body_flat<'a>(t: &'a AsmTree) -> impl Fn(&str) -> Result<(String, [f64; 16]), String> + 'a {
        move |p: &str| worlds(t).into_iter().find(|w| w.0 == p).map(|w| (w.0, w.1)).ok_or_else(|| format!("no `{p}`"))
    }

    const Z: [f64; 3] = [0.0, 0.0, 1.0];
    const X: [f64; 3] = [1.0, 0.0, 0.0];

    /// A shaft (B, 50 mm up z) in a plate (A at the origin): concentric along z plus a coincident face: revolute about z.
    fn hinge() -> (AsmTree, Vec<u8>) {
        let pa = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0]);
        // B turned a quarter about z (rows: x -> y), at (0, 0, 0.05)
        let pb = sw([0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.05]);
        let t = tree(vec![comp("A-1", pa), comp("B-1", pb)]);
        let mut d = vec![0x58, 1, 0, 0, 3, 0];
        mate(&mut d, "moMateConcentric", "Concentric1", 0x20, &[(pa, SideGeomM::Axis([0.01, 0.02, 0.0], Z, 0.004), Some("A-1@TOP")), (pb, SideGeomM::Axis([0.01, 0.02, 0.05], [0.0, 0.0, -1.0], 0.004), Some("B-1@TOP"))]);
        mate(&mut d, "moMateCoincident", "Coincident1", 0x21, &[(pa, SideGeomM::Plane([0.0, 0.0, 0.01], Z), None), (pb, SideGeomM::Plane([0.03, 0.0, 0.01], [0.0, 0.0, -1.0]), None)]);
        (t, d)
    }

    #[test]
    fn concentric_and_coincident_make_a_revolute_joint() {
        let (t, d) = hinge();
        let l = parse_list(&d, 0);
        assert_eq!(l.mates.len(), 2);
        let c = convert(&t, &l, &body_flat(&t));
        assert!(c.outcomes.iter().all(|o| o.joint == Some(0)), "{:?}", c.outcomes);
        assert_eq!(c.joints.len(), 1);
        let j = &c.joints[0];
        assert_eq!((j.kind, j.a.as_str(), j.b.as_str()), (JointKind::Revolute, "A-1", "B-1"));
        // the axis: through (10, 20) mm along z
        assert!(off_line([10.0, 20.0, 0.0], j.frame.o, j.frame.z) < 1e-9 && sin_between(j.frame.z, Z) < 1e-12);
        // the local frames placed by the tree's placements are the joint frame, and hold the joint
        let w = worlds(&t);
        let fa = frame_by(&w[0].1, &j.local_a);
        let fb = frame_by(&w[1].1, &j.local_b);
        let (p, a) = joint_residual(j.kind, &fa, &fb);
        assert!(p < 1e-9 && a < 1e-12);
        // B's local frame is in its own (turned) coordinates: the axis point (10, 20, 50) is at (20, -10, 0) there
        assert!(off_line([20.0, -10.0, 0.0], j.local_b.o, j.local_b.z) < 1e-9);
        assert_eq!(c.outcomes[0].components, Some(("A-1".to_string(), "B-1".to_string())));
    }

    #[test]
    fn single_mates_give_their_kinds() {
        let pa = ID;
        let pb = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.1, 0.0, 0.0]);
        let t = tree(vec![comp("A-1", pa), comp("B-1", pb)]);
        let run = |class: &str, ga: SideGeomM, gb: SideGeomM| {
            let mut d = vec![0u8; 6];
            mate(&mut d, class, "M1", 0x30, &[(pa, ga, None), (pb, gb, None)]);
            let l = parse_list(&d, 0);
            convert(&t, &l, &body_flat(&t))
        };
        // coincident planes: planar
        let c = run("moMateCoincident", SideGeomM::Plane([0.0, 0.0, 0.02], Z), SideGeomM::Plane([0.1, 0.0, 0.02], Z));
        assert_eq!(c.joints.get(0).map(|j| j.kind), Some(JointKind::Planar), "{:?}", c.outcomes);
        // concentric axes: cylindrical
        let c = run("moMateConcentric", SideGeomM::Axis([0.05, 0.0, 0.0], X, 0.003), SideGeomM::Axis([0.07, 0.0, 0.0], X, 0.003));
        assert_eq!(c.joints.get(0).map(|j| j.kind), Some(JointKind::Cylindrical), "{:?}", c.outcomes);
        // distance between parallel planes 5 mm apart: planar at the stored gap
        let c = run("moMateDistanceDim_c", SideGeomM::Plane([0.0, 0.0, 0.02], Z), SideGeomM::Plane([0.1, 0.0, 0.025], [0.0, 0.0, -1.0]));
        assert_eq!(c.joints.get(0).map(|j| j.kind), Some(JointKind::Planar), "{:?}", c.outcomes);
        // a parallel mate alone leaves four free motions: skipped
        let c = run("moMateParallel", SideGeomM::Plane([0.0, 0.0, 0.02], Z), SideGeomM::Plane([0.1, 0.0, 0.07], Z));
        assert!(c.joints.is_empty());
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("4 free motions"), "{:?}", c.outcomes);
        // coincident points: a ball, which the kernel has no joint for
        let c = run("moMateCoincident", SideGeomM::Point([0.0, 0.0, 0.02]), SideGeomM::Point([0.0, 0.0, 0.02]));
        assert!(c.joints.is_empty());
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("not a cylindrical or planar"), "{:?}", c.outcomes);
        // a coincident mate that does not hold (planes 1 mm apart): dropped, with its residual
        let c = run("moMateCoincident", SideGeomM::Plane([0.0, 0.0, 0.02], Z), SideGeomM::Plane([0.1, 0.0, 0.021], Z));
        assert!(c.joints.is_empty());
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("does not hold"));
        assert!((c.outcomes[0].residual.unwrap().0 - 1.0).abs() < 1e-9);
        // tangent: no counterpart
        let c = run("moMateTangent", SideGeomM::Plane([0.0, 0.0, 0.02], Z), SideGeomM::Axis([0.1, 0.0, 0.025], X, 0.005));
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("tangent"));
        // coincident between two axes (a circle cannot be told from a cylinder's axis): refused
        let c = run("moMateCoincident", SideGeomM::Axis([0.05, 0.0, 0.0], X, 0.003), SideGeomM::Axis([0.07, 0.0, 0.0], X, 0.003));
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("circle"));
    }

    #[test]
    fn three_planes_fasten_and_a_slide_is_a_slider() {
        let pa = ID;
        let pb = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.01, 0.02, 0.03]);
        let t = tree(vec![comp("A-1", pa), comp("B-1", pb)]);
        let planes = |ns: &[[f64; 3]]| {
            let mut d = vec![0u8; 6];
            for (k, n) in ns.iter().enumerate() {
                let p = [0.01 * n[0], 0.02 * n[1], 0.03 * n[2]];
                mate(&mut d, "moMateCoincident", &format!("Coincident{k}"), 0x40 + k as u32, &[(pa, SideGeomM::Plane(p, *n), None), (pb, SideGeomM::Plane(p, *n), None)]);
            }
            convert(&t, &parse_list(&d, 0), &body_flat(&t))
        };
        let c = planes(&[X, [0.0, 1.0, 0.0], Z]);
        assert_eq!(c.joints.len(), 1);
        assert_eq!(c.joints[0].kind, JointKind::Fastened);
        assert_eq!(c.joints[0].mates, vec![0, 1, 2]);
        let c = planes(&[X, [0.0, 1.0, 0.0]]);
        assert_eq!(c.joints[0].kind, JointKind::Slider);
        assert!(sin_between(c.joints[0].frame.z, Z) < 1e-9);
    }

    #[test]
    fn sides_must_be_on_the_components_the_tree_places_there() {
        let (t, d) = hinge();
        let l = parse_list(&d, 0);
        // B moved in the tree since the mates were solved: no component at B's stored placement
        let mut t2 = t.clone();
        t2.components[1].transform[3] += 1.0;
        let c = convert(&t2, &l, &body_flat(&t2));
        assert!(c.joints.is_empty());
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("out of date"), "{:?}", c.outcomes);
        // two components at A's placement: the side's name picks A-1 (concentric); the coincident mate's sides have no name and
        // its operands none either: refused
        let mut t3 = t.clone();
        let mut twin = t.components[0].clone();
        twin.name = "A-2".into();
        t3.components.push(twin);
        let c = convert(&t3, &l, &body_flat(&t3));
        assert_eq!(c.outcomes[0].components.as_ref().map(|x| x.0.as_str()), Some("A-1"));
        assert!(c.outcomes[1].reason.as_deref().unwrap().contains("single one out"), "{:?}", c.outcomes);
        // a suppressed mate and a part not supplied
        let mut l2 = l.clone();
        l2.mates[0].suppressed = true;
        let none = |p: &str| -> Result<(String, [f64; 16]), String> { if p == "B-1" { Err("the part of `B-1` was not supplied".into()) } else { Ok((p.to_string(), ID)) } };
        let c = convert(&t, &l2, &none);
        assert_eq!(c.outcomes[0].reason.as_deref(), Some("suppressed in this configuration"));
        assert!(c.outcomes[1].reason.as_deref().unwrap().contains("not supplied"));
        // a rigid sub-assembly holding both: one body
        let one = |_: &str| -> Result<(String, [f64; 16]), String> { Ok(("F1".to_string(), ID)) };
        let c = convert(&t, &l, &one);
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("one rigid body"));
    }

    #[test]
    fn a_skipped_mate_on_the_same_pair_keeps_the_joint_out() {
        let pa = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0]);
        let pb = sw([0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.05]);
        let pc = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.5, 0.0, 0.0]);
        // a tangent mate between A and B as well (no joint counterpart): the revolute would leave B freer than the assembly
        let (t, mut d) = hinge();
        mate(&mut d, "moMateTangent", "Tangent1", 0x22, &[(pa, SideGeomM::Plane([0.0, 0.0, 0.03], Z), None), (pb, SideGeomM::Axis([0.0, 0.0, 0.034], X, 0.004), None)]);
        let l = parse_list(&d, 0);
        assert_eq!(l.mates.len(), 3);
        let c = convert(&t, &l, &body_flat(&t));
        assert!(c.joints.is_empty(), "{:?}", c.joints);
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("Tangent1"), "{:?}", c.outcomes);
        // the same tangent mate between B and a third part C does not touch the A-B pair
        let mut t2 = t.clone();
        t2.components.push(comp("C-1", pc));
        let (_, mut e) = hinge();
        mate(&mut e, "moMateTangent", "Tangent1", 0x22, &[(pc, SideGeomM::Plane([0.5, 0.0, 0.03], Z), None), (pb, SideGeomM::Axis([0.0, 0.0, 0.034], X, 0.004), None)]);
        let c = convert(&t2, &parse_list(&e, 0), &body_flat(&t2));
        assert_eq!(c.joints.len(), 1, "{:?}", c.outcomes);
    }

    #[test]
    fn the_second_placement_picks_the_component_inside_a_sub_assembly() {
        // S-1 (a sub-assembly at 0.1 m along x) holds A-1 50 mm up z; C-1, a top-level part, sits where A-1 does; B-1 apart
        let ps = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.1, 0.0, 0.0]);
        let pa_local = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.05]);
        let pa = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.1, 0.0, 0.05]);
        let pb = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.3, 0.0, 0.0]);
        let mut s = comp("S-1", ps);
        s.children = vec![comp("A-1", pa_local)];
        let t = tree(vec![s, comp("C-1", pa), comp("B-1", pb)]);
        let run = |top: [f64; 16]| {
            let mut d = vec![0u8; 6];
            mate(&mut d, "moMateCoincident", "Coincident1", 0x30, &[]);
            d.truncate(d.len() - 6);
            write_side_in(&mut d, &pa, &top, 0x30, 0, 15000, &SideGeomM::Plane([0.1, 0.0, 0.06], Z));
            write_side(&mut d, &pb, 0x30, 1, 15000, &SideGeomM::Plane([0.3, 0.0, 0.06], Z));
            d.extend_from_slice(&[0; 6]);
            convert(&t, &parse_list(&d, 0), &body_flat(&t))
        };
        // second placement the sub-assembly's: the side is on S-1/A-1
        let c = run(ps);
        assert_eq!(c.outcomes[0].components.as_ref().map(|x| x.0.as_str()), Some("S-1/A-1"), "{:?}", c.outcomes);
        assert_eq!(c.joints.len(), 1);
        // both placements the same: the top-level C-1
        let c = run(pa);
        assert_eq!(c.outcomes[0].components.as_ref().map(|x| x.0.as_str()), Some("C-1"), "{:?}", c.outcomes);
        // a second placement no top-level component has: refused
        let c = run(pb);
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("second stored placement"), "{:?}", c.outcomes);
    }

    #[test]
    fn a_wrong_name_or_a_mate_number_mismatch_is_refused() {
        let pa = ID;
        let pb = sw([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], [0.1, 0.0, 0.0]);
        let t = tree(vec![comp("A-1", pa), comp("B-1", pb)]);
        let mut d = vec![0u8; 6];
        mate(&mut d, "moMateCoincident", "Coincident1", 0x30, &[(pa, SideGeomM::Plane([0.0, 0.0, 0.02], Z), Some("B-1@TOP")), (pb, SideGeomM::Plane([0.1, 0.0, 0.02], Z), None)]);
        let c = convert(&t, &parse_list(&d, 0), &body_flat(&t));
        assert!(c.outcomes[0].reason.as_deref().unwrap().contains("does not name"), "{:?}", c.outcomes);
        // sides numbered for another mate (files that write their own numbers): refused with the version
        let mut e = vec![0u8; 6];
        mate(&mut e, "moMateCoincident", "Coincident1", 0x30, &[]);
        e.truncate(e.len() - 6);
        write_side(&mut e, &pa, 0x99, 0, 14000, &SideGeomM::Plane([0.0, 0.0, 0.02], Z));
        write_side(&mut e, &pb, 0x9a, 1, 14000, &SideGeomM::Plane([0.1, 0.0, 0.02], Z));
        let c = convert(&t, &parse_list(&e, 0), &body_flat(&t));
        let why = c.outcomes[0].reason.as_deref().unwrap();
        assert!(why.contains("0 side record(s)") && why.contains("14000"), "{why}");
    }

    #[test]
    fn row_spaces_and_classifier_agree_on_every_kind() {
        let c = [1.0, 2.0, 3.0];
        let f = Frame3::from_oz([5.0, -2.0, 7.0], unit([1.0, 1.0, 0.0]).unwrap());
        for k in [JointKind::Fastened, JointKind::Revolute, JointKind::Slider, JointKind::Cylindrical, JointKind::Planar] {
            let rows = joint_rows(k, &f, c, 20.0);
            let null = null_space(&rows);
            let (kk, ff) = classify(&null, c, 20.0, (f.o, f.z)).unwrap();
            assert_eq!(kk, k);
            if k != JointKind::Fastened {
                assert!(sin_between(ff.z, f.z) < 1e-9, "{k:?}");
            }
            if matches!(k, JointKind::Revolute | JointKind::Cylindrical) {
                assert!(off_line(f.o, ff.o, ff.z) < 1e-6, "{k:?}");
            }
        }
        assert!(name_fits("Part-2@Top/Sub-1", "Sub-1/Part-2"));
        assert!(name_fits("Front Plane@Part-2@Top/Sub-1", "Sub-1/Part-2"));
        assert!(name_fits("Sub-1@Top/Part-2@Sub", "Sub-1/Part-2"));
        assert!(!name_fits("B-1@TOP", "A-1"));
    }
}
