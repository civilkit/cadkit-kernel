//! Smooth G1-tangent and elliptical bullet domes on planar faces (`ck-ops/src/dome.rs`).
//!
//! Algorithm inspired by PimpMyFreeCAD's `dome.py` (MIT License, Copyright 2026 Sedat Kuran):
//! - **Smooth / G1-tangent height-field dome**: minimizes thin-plate bending energy in a uniform
//!   cubic B-spline height field `h(x, y)` via the Ritz method (banded Cholesky solve), enforcing
//!   `h = 0` and `dh/dn = neighbor_slope` on boundary edges. Supports arbitrary planar outlines
//!   including holes and concave profiles, and replaces the planar face directly in the solid.
//! - **Elliptical bullet dome**: when all adjacent walls are steep (`>= 30 deg`, e.g. vertical
//!   walls, cones, chamfers) on a single star-shaped outer loop, builds exact rational quadratic
//!   NURBS quarter-ellipse patches rising tangent to each wall to a single apex, knits them into a
//!   closed solid tool, and unions/cuts with the base solid.

use crate::boolean::{boolean, Op};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, VertexId};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

const FREE_DEG: f64 = 60.0;
const WALL_DEG: f64 = 30.0;
const CORNER_DEG: f64 = 10.0;
const CELLS: [usize; 2] = [24, 36];
const GAP_OK: f64 = 1e-3;
const LAMBDA: f64 = 1e6;
const GHOST: f64 = 1e-5;
const MARGIN: usize = 3;
const SUB: usize = 5;

/// Options for [`dome`].
#[derive(Debug, Clone, Copy)]
pub struct DomeOpts {
    /// Peak height of the dome (positive, in mm).
    pub height: f64,
    /// If true, dome goes inward (concave dish) instead of outward.
    pub flip: bool,
    /// If true (default), match tangent slope of adjacent faces (G1). If false, start flat (free bump/dish).
    pub tangent: bool,
    /// `None` = auto (elliptical bullet dome when all walls are steep >= 30 deg and no holes;
    /// otherwise smooth thin-plate B-spline dome). `Some(true)` forces elliptical; `Some(false)`
    /// forces smooth height-field B-spline.
    pub elliptical: Option<bool>,
}

impl Default for DomeOpts {
    fn default() -> Self {
        Self { height: 5.0, flip: false, tangent: true, elliptical: None }
    }
}

/// Error returned by [`dome`].
#[derive(Debug, Clone)]
pub struct DomeError {
    pub code: String,
    pub detail: String,
}

impl DomeError {
    fn new(code: &str, detail: impl Into<String>) -> Self {
        Self { code: code.into(), detail: detail.into() }
    }
}

/// Evaluate uniform cubic B-spline basis `N`, first derivative `D`, and second derivative `S`
/// at local cell parameter `s in [0, 1]`.
fn cubic_basis(s: f64) -> ([f64; 4], [f64; 4], [f64; 4]) {
    let r = 1.0 - s;
    let s2 = s * s;
    let s3 = s2 * s;
    let r2 = r * r;
    let r3 = r2 * r;
    let n = [
        r3 / 6.0,
        (3.0 * s3 - 6.0 * s2 + 4.0) / 6.0,
        (-3.0 * s3 + 3.0 * s2 + 3.0 * s + 1.0) / 6.0,
        s3 / 6.0,
    ];
    let d = [
        (-3.0 * r2) / 6.0,
        (9.0 * s2 - 12.0 * s) / 6.0,
        (-9.0 * s2 + 6.0 * s + 3.0) / 6.0,
        (3.0 * s2) / 6.0,
    ];
    let ss = [
        (6.0 * r) / 6.0,
        (18.0 * s - 12.0) / 6.0,
        (-18.0 * s + 6.0) / 6.0,
        (6.0 * s) / 6.0,
    ];
    (n, d, ss)
}

/// Even-odd point-in-polygon test against 2D closed loops.
fn point_in_loops(p: Vec2, loops: &[Vec<Vec2>]) -> bool {
    let mut inside = false;
    for lp in loops {
        if lp.len() < 2 {
            continue;
        }
        for w in lp.windows(2) {
            let (a, b) = (w[0], w[1]);
            if (a.y > p.y) != (b.y > p.y) {
                let x_hit = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
                if x_hit > p.x {
                    inside = !inside;
                }
            }
        }
    }
    inside
}

fn neighbor_face(b: &Body, e: EdgeId, f: FaceId) -> Option<FaceId> {
    b.edge_faces(e).into_iter().find(|&nf| nf != f)
}

fn face_outward_normal_at(b: &Body, f: FaceId, p: Vec3) -> Option<Vec3> {
    let face = b.face(f);
    let n = match &face.surface {
        Surface::Plane { frame } => frame.z,
        s => {
            let (u, v) = s.closest_param(p);
            s.normal(u, v)
        }
    };
    let n = if face.sense { n } else { -n };
    n.try_normalize()
}

/// Build a canonical planar frame `(o, x, y, n)` for planar face `f`, with `n` outward and `x`
/// aligned to the longest straight edge (or the outer loop's principal axis).
fn planar_frame(b: &Body, f: FaceId) -> Option<(Vec3, Vec3, Vec3, Vec3)> {
    let n = b.planar_normal(f).try_normalize()?;
    let face = b.face(f);
    let outer = *face.loops.first()?;
    let mut pts = Vec::new();
    let mut best_line: Option<(f64, Vec3)> = None;
    for &co in &b.loops[outer.idx()].coedges {
        let e = b.coedge(co).edge;
        let ed = b.edge(e);
        if matches!(ed.curve, Curve::Line { .. }) {
            let p0 = b.vertex(ed.v0).p;
            let p1 = b.vertex(ed.v1).p;
            let len = (p1 - p0).len();
            if len > 1e-9 && best_line.is_none_or(|(bl, _)| len > bl) {
                best_line = Some((len, (p1 - p0) / len));
            }
        }
        let n_samp = if matches!(ed.curve, Curve::Line { .. }) { 4 } else { 32 };
        for i in 0..n_samp {
            let frac = i as f64 / n_samp as f64;
            let t = if b.coedge(co).rev {
                ed.t1 + (ed.t0 - ed.t1) * frac
            } else {
                ed.t0 + (ed.t1 - ed.t0) * frac
            };
            pts.push(ed.curve.eval(t));
        }
    }
    if pts.is_empty() {
        return None;
    }
    let o = pts.iter().copied().fold(Vec3::ZERO, |acc, p| acc + p) * (1.0 / pts.len() as f64);
    let x_raw = if let Some((_, dir)) = best_line {
        dir
    } else {
        // 2D principal axis of outer loop points in any plane basis perpendicular to `n`.
        let tmp = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        let u0 = tmp.cross(n).normalize();
        let v0 = n.cross(u0);
        let (mut cxx, mut cxy, mut cyy) = (0.0, 0.0, 0.0);
        for &p in &pts {
            let d = p - o;
            let a = d.dot(u0);
            let bb = d.dot(v0);
            cxx += a * a;
            cxy += a * bb;
            cyy += bb * bb;
        }
        let theta = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
        u0 * theta.cos() + v0 * theta.sin()
    };
    let x = (x_raw - n * x_raw.dot(n)).try_normalize()?;
    let y = n.cross(x).try_normalize()?;
    Some((o, x, y, n))
}

/// Discretize all boundary loops of `f` into 2D closed polylines in frame `(o, x, y)`.
fn discretize_loops_2d(b: &Body, f: FaceId, o: Vec3, x: Vec3, y: Vec3) -> Vec<Vec<Vec2>> {
    let to2 = |p: Vec3| Vec2::new((p - o).dot(x), (p - o).dot(y));
    let mut out = Vec::new();
    for &lp in &b.face(f).loops {
        let mut poly = Vec::new();
        for &co in &b.loops[lp.idx()].coedges {
            let e = b.coedge(co).edge;
            let ed = b.edge(e);
            let rev = b.coedge(co).rev;
            let n_samp = if matches!(ed.curve, Curve::Line { .. }) { 4 } else { 48 };
            for i in 0..n_samp {
                let frac = i as f64 / n_samp as f64;
                let t = if rev {
                    ed.t1 + (ed.t0 - ed.t1) * frac
                } else {
                    ed.t0 + (ed.t1 - ed.t0) * frac
                };
                poly.push(to2(ed.curve.eval(t)));
            }
        }
        if let Some(&first) = poly.first() {
            poly.push(first);
        }
        out.push(poly);
    }
    out
}

/// Symmetric positive-definite banded Cholesky factorization `A = L * L^T` and solve for multiple
/// right-hand sides.
///
/// `band` stores the lower triangle of `A` in row-major banded format of size `n * (bw + 1)`,
/// where entry `(i, j)` for `j <= i <= j + bw` is at `band[i * (bw + 1) + (i - j)]`.
fn banded_cholesky_solve(n: usize, bw: usize, band: &mut [f64], rhs: &mut [&mut [f64]]) -> bool {
    let stride = bw + 1;
    // Factor A = L * L^T in place.
    for i in 0..n {
        let j_min = i.saturating_sub(bw);
        for j in j_min..=i {
            let mut sum = band[i * stride + (i - j)];
            let k_min = i.saturating_sub(bw);
            for k in k_min..j {
                sum -= band[i * stride + (i - k)] * band[j * stride + (j - k)];
            }
            if i == j {
                if !(sum > 0.0 && sum.is_finite()) {
                    return false;
                }
                band[i * stride] = sum.sqrt();
            } else {
                band[i * stride + (i - j)] = sum / band[j * stride];
            }
        }
    }
    // Solve L * y = b, then L^T * x = y for each RHS.
    for b in rhs.iter_mut() {
        for i in 0..n {
            let j_min = i.saturating_sub(bw);
            let mut sum = b[i];
            for j in j_min..i {
                sum -= band[i * stride + (i - j)] * b[j];
            }
            b[i] = sum / band[i * stride];
        }
        for i in (0..n).rev() {
            let k_max = (i + bw).min(n - 1);
            let mut sum = b[i];
            for k in (i + 1)..=k_max {
                sum -= band[k * stride + (k - i)] * b[k];
            }
            b[i] = sum / band[i * stride];
        }
    }
    true
}

/// Clamp a uniform cubic B-spline surface to `[u0, u1] x [v0, v1]` by inserting knots to
/// multiplicity 4 at both ends and slicing out the active control net.
fn clamp_cubic_bsurf(s: &BSplineSurface, u0: f64, u1: f64, v0: f64, v1: f64) -> Result<BSplineSurface, String> {
    let mut cur = s.clone();
    // Insert knots until endpoints have multiplicity `deg + 1 = 4`.
    let count_mult = |knots: &[f64], target: f64| knots.iter().filter(|&&k| (k - target).abs() < 1e-10).count();
    let r_u0 = 4usize.saturating_sub(count_mult(&cur.knots_u, u0));
    if r_u0 > 0 {
        cur = cur.insert_knot_u(u0, r_u0);
    }
    let r_u1 = 4usize.saturating_sub(count_mult(&cur.knots_u, u1));
    if r_u1 > 0 {
        cur = cur.insert_knot_u(u1, r_u1);
    }
    let r_v0 = 4usize.saturating_sub(count_mult(&cur.knots_v, v0));
    if r_v0 > 0 {
        cur = cur.insert_knot_v(v0, r_v0);
    }
    let r_v1 = 4usize.saturating_sub(count_mult(&cur.knots_v, v1));
    if r_v1 > 0 {
        cur = cur.insert_knot_v(v1, r_v1);
    }

    let iu0 = cur.knots_u.iter().position(|&k| (k - u0).abs() < 1e-10).ok_or("u0 knot missing")?;
    let iu1 = cur.knots_u.iter().rposition(|&k| (k - u1).abs() < 1e-10).ok_or("u1 knot missing")?;
    let iv0 = cur.knots_v.iter().position(|&k| (k - v0).abs() < 1e-10).ok_or("v0 knot missing")?;
    let iv1 = cur.knots_v.iter().rposition(|&k| (k - v1).abs() < 1e-10).ok_or("v1 knot missing")?;

    let ku: Vec<f64> = cur.knots_u[iu0..=iu1].to_vec();
    let kv: Vec<f64> = cur.knots_v[iv0..=iv1].to_vec();
    let nu = ku.len() - 4;
    let nv = kv.len() - 4;
    let mut ctrl = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        for j in 0..nv {
            ctrl.push(cur.cp(iu0 + i, iv0 + j));
        }
    }
    BSplineSurface::new(3, 3, ku, kv, nu, nv, ctrl, None)
}

struct HeightField {
    o: Vec3,
    x: Vec3,
    y: Vec3,
    n: Vec3,
    org: Vec2,
    dx: f64,
    dy: f64,
    nc: usize,
    np: usize,
    h1: Vec<f64>,
    hg: Vec<f64>,
    z1: Vec<f64>,
    zg: Vec<f64>,
    /// True if any non-steep boundary edge had a nonzero tangent slope (> 1 deg).
    has_tangent_slope: bool,
}

impl HeightField {
    fn to2(&self, p: Vec3) -> Vec2 {
        let d = p - self.o;
        Vec2::new(d.dot(self.x), d.dot(self.y))
    }

    fn eval_basis(&self, p: Vec2) -> ([usize; 16], [f64; 16], [f64; 16], [f64; 16]) {
        let tu = (p.x - self.org.x) / self.dx;
        let tv = (p.y - self.org.y) / self.dy;
        let iu = (tu.floor() as isize).clamp(0, (self.nc - 1) as isize) as usize;
        let iv = (tv.floor() as isize).clamp(0, (self.nc - 1) as isize) as usize;
        let (nu, du, _) = cubic_basis(tu - iu as f64);
        let (nv, dv, _) = cubic_basis(tv - iv as f64);
        let mut ids = [0usize; 16];
        let mut val = [0.0; 16];
        let mut rx = [0.0; 16];
        let mut ry = [0.0; 16];
        let mut idx = 0;
        for a in 0..4 {
            for b in 0..4 {
                ids[idx] = (iu + a) * self.np + (iv + b);
                val[idx] = nu[a] * nv[b];
                rx[idx] = (du[a] * nv[b]) / self.dx;
                ry[idx] = (nu[a] * dv[b]) / self.dy;
                idx += 1;
            }
        }
        (ids, val, rx, ry)
    }

    fn solve(body: &Body, face: FaceId, cells: usize, tangent: bool) -> Result<Self, DomeError> {
        let (o, x, y, n) = planar_frame(body, face)
            .ok_or_else(|| DomeError::new("domeFailed", "could not build planar frame"))?;
        let loops = discretize_loops_2d(body, face, o, x, y);
        let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
        let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for lp in &loops {
            for &p in lp {
                lo.x = lo.x.min(p.x);
                lo.y = lo.y.min(p.y);
                hi.x = hi.x.max(p.x);
                hi.y = hi.y.max(p.y);
            }
        }
        let span_x = hi.x - lo.x;
        let span_y = hi.y - lo.y;
        let min_span = span_x.min(span_y);
        let max_span = span_x.max(span_y);
        if !(min_span > 1e-2 && max_span.is_finite()) {
            return Err(DomeError::new("domeFailed", "face is too narrow for a dome"));
        }
        if max_span / min_span > 500.0 {
            return Err(DomeError::new("domeFailed", "face aspect ratio is too extreme for a dome"));
        }
        let dx = span_x / cells as f64;
        let dy = span_y / cells as f64;
        let org = Vec2::new(lo.x - MARGIN as f64 * dx, lo.y - MARGIN as f64 * dy);
        let nc = cells + 2 * MARGIN;
        let np = nc + 3;

        let mut fld = HeightField {
            o,
            x,
            y,
            n,
            org,
            dx,
            dy,
            nc,
            np,
            h1: vec![],
            hg: vec![],
            z1: vec![],
            zg: vec![],
            has_tangent_slope: false,
        };

        // 1. Sample boundary points, inward 2D normals, and neighbor slopes.
        let mut bp = Vec::new();
        let mut bn = Vec::new();
        let mut bg = Vec::new();
        let mut bfree = Vec::new();
        let mut ends: Vec<(Vec2, Vec2)> = Vec::new();
        let mut max_target_deg = 0.0f64;

        for &lp in &body.face(face).loops {
            for &co in &body.loops[lp.idx()].coedges {
                let e = body.coedge(co).edge;
                let ed = body.edge(e);
                let rev = body.coedge(co).rev;
                let nb = neighbor_face(body, e, face);
                // Measure edge span in anisotropic grid-cell units so thin strips never allocate millions of samples.
                let mut cell_len = 0.0f64;
                let mut prev_p2 = fld.to2(ed.curve.eval(ed.t0));
                for i in 1..=8 {
                    let cur_p2 = fld.to2(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * (i as f64 / 8.0)));
                    cell_len += ((cur_p2.x - prev_p2.x) / dx).hypot((cur_p2.y - prev_p2.y) / dy);
                    prev_p2 = cur_p2;
                }
                let n_seg = ((cell_len * 3.0).ceil() as usize).clamp(8, 128);
                let mut e_pts = Vec::with_capacity(n_seg + 1);
                let mut e_nrm = Vec::with_capacity(n_seg + 1);
                for i in 0..=n_seg {
                    let frac = i as f64 / n_seg as f64;
                    let t = if rev {
                        ed.t1 + (ed.t0 - ed.t1) * frac
                    } else {
                        ed.t0 + (ed.t1 - ed.t0) * frac
                    };
                    let p3 = ed.curve.eval(t);
                    let mut tan3 = ed.curve.deriv(t);
                    if rev {
                        tan3 = -tan3;
                    }
                    let tan3 = (tan3 - n * tan3.dot(n)).try_normalize().unwrap_or(x);
                    // On a face with outward normal `n`, coedge interior is to the left: `n x tan3`.
                    let in3 = n.cross(tan3).try_normalize().unwrap_or(y);
                    let p2 = fld.to2(p3);
                    let n2 = Vec2::new(in3.dot(x), in3.dot(y)).normalize();
                    let (g_val, is_free) = if let Some(nf) = nb {
                        if let Some(m) = face_outward_normal_at(body, nf, p3) {
                            let ang = (-(m.dot(in3))).atan2(m.dot(n));
                            let deg = ang.to_degrees();
                            if deg.abs() > FREE_DEG {
                                (0.0, true)
                            } else {
                                if tangent && deg > 1.0 {
                                    max_target_deg = max_target_deg.max(deg);
                                }
                                (ang.clamp(0.0, FREE_DEG.to_radians()).tan(), false)
                            }
                        } else {
                            (0.0, false)
                        }
                    } else {
                        (0.0, false)
                    };
                    e_pts.push(p2);
                    e_nrm.push(n2);
                    bp.push(p2);
                    bn.push(n2);
                    bg.push(if tangent { g_val } else { 0.0 });
                    bfree.push(is_free);
                }
                if let (Some(&p0), Some(&n0), Some(&p1), Some(&n1)) =
                    (e_pts.first(), e_nrm.first(), e_pts.last(), e_nrm.last())
                {
                    ends.push((p0, n0));
                    ends.push((p1, n1));
                }
            }
        }

        // Taper target slope to 0 near sharp corners (> CORNER_DEG) so h = 0 doesn't crease.
        let cos_corner = CORNER_DEG.to_radians().cos();
        let taper_r = 3.0 * dx.max(dy);
        let mut corners = Vec::new();
        for i in 0..ends.len() {
            for j in (i + 1)..ends.len() {
                if (ends[i].0 - ends[j].0).len() < 1e-5 && ends[i].1.dot(ends[j].1) < cos_corner {
                    corners.push(ends[i].0);
                }
            }
        }
        for c in corners {
            for k in 0..bp.len() {
                let s = ((bp[k] - c).len() / taper_r).clamp(0.0, 1.0);
                bg[k] *= s * s * (3.0 - 2.0 * s);
            }
        }

        // 2. Precompute 5x5 sub-cell bending energy and load tables.
        let mut ns = [[0.0; 4]; SUB];
        let mut ds = [[0.0; 4]; SUB];
        let mut ss = [[0.0; 4]; SUB];
        for k in 0..SUB {
            let (nv, dv, sv) = cubic_basis((k as f64 + 0.5) / SUB as f64);
            ns[k] = nv;
            ds[k] = dv;
            ss[k] = sv;
        }
        let area = (dx * dy) / ((SUB * SUB) as f64);
        let mut tab = vec![[[0.0f64; 16]; 16]; SUB * SUB];
        let mut load = vec![[0.0f64; 16]; SUB * SUB];
        let mut full = [[0.0f64; 16]; 16];
        for a in 0..SUB {
            for b in 0..SUB {
                let mut bxx = [0.0; 16];
                let mut byy = [0.0; 16];
                let mut bxy = [0.0; 16];
                let mut ld = [0.0; 16];
                let mut idx = 0;
                for p in 0..4 {
                    for q in 0..4 {
                        bxx[idx] = (ss[a][p] * ns[b][q]) / (dx * dx);
                        byy[idx] = (ns[a][p] * ss[b][q]) / (dy * dy);
                        bxy[idx] = (ds[a][p] * ds[b][q]) / (dx * dy);
                        ld[idx] = ns[a][p] * ns[b][q] * area;
                        idx += 1;
                    }
                }
                let ab = a * SUB + b;
                load[ab] = ld;
                for r in 0..16 {
                    for c in 0..16 {
                        let v = (bxx[r] * bxx[c] + byy[r] * byy[c] + 2.0 * bxy[r] * bxy[c]) * area;
                        tab[ab][r][c] = v;
                        full[r][c] += v;
                    }
                }
            }
        }

        // 3. Evaluate interior mask on (nc * SUB) x (nc * SUB) sub-points.
        let n_sub_u = nc * SUB;
        let n_sub_v = nc * SUB;
        let mut mask = vec![false; n_sub_u * n_sub_v];
        let mut interior_pts = Vec::new();
        for iu in 0..n_sub_u {
            let px = org.x + ((iu as f64 + 0.5) / SUB as f64) * dx;
            for iv in 0..n_sub_v {
                let py = org.y + ((iv as f64 + 0.5) / SUB as f64) * dy;
                let p = Vec2::new(px, py);
                if point_in_loops(p, &loops) {
                    mask[iu * n_sub_v + iv] = true;
                    interior_pts.push(p);
                }
            }
        }
        if interior_pts.is_empty() {
            return Err(DomeError::new("domeFailed", "no interior sample points on face"));
        }

        // 4. Assemble symmetric banded system (half-bandwidth = 3 * np + 3).
        let n_dof = np * np;
        let bw = 3 * np + 3;
        let stride = bw + 1;
        let mut band = vec![0.0f64; n_dof * stride];
        let mut f_vec = vec![0.0f64; n_dof];
        let mut g_vec = vec![0.0f64; n_dof];
        let mut active = vec![false; n_dof];

        let scale = dx * dy;
        let add_sym = |band: &mut [f64], r: usize, c: usize, val: f64| {
            let (hi, lo) = if r >= c { (r, c) } else { (c, r) };
            band[hi * stride + (hi - lo)] += val;
        };

        for i in 0..nc {
            for j in 0..nc {
                let mut any_in = false;
                let mut all_in = true;
                for a in 0..SUB {
                    let row = (i * SUB + a) * n_sub_v + j * SUB;
                    for b in 0..SUB {
                        if mask[row + b] {
                            any_in = true;
                        } else {
                            all_in = false;
                        }
                    }
                }
                if !any_in {
                    continue;
                }
                let mut ids = [0usize; 16];
                let mut idx = 0;
                for a in 0..4 {
                    for b in 0..4 {
                        ids[idx] = (i + a) * np + (j + b);
                        active[ids[idx]] = true;
                        idx += 1;
                    }
                }
                if all_in {
                    for r in 0..16 {
                        for c in 0..=r {
                            add_sym(&mut band, ids[r], ids[c], scale * full[r][c]);
                        }
                    }
                    for a in 0..SUB {
                        for b in 0..SUB {
                            let ld = &load[a * SUB + b];
                            for r in 0..16 {
                                f_vec[ids[r]] += ld[r] / scale;
                            }
                        }
                    }
                } else {
                    for a in 0..SUB {
                        let row = (i * SUB + a) * n_sub_v + j * SUB;
                        for b in 0..SUB {
                            if !mask[row + b] {
                                continue;
                            }
                            let ab = a * SUB + b;
                            for r in 0..16 {
                                f_vec[ids[r]] += load[ab][r] / scale;
                                for c in 0..=r {
                                    add_sym(&mut band, ids[r], ids[c], scale * tab[ab][r][c]);
                                }
                            }
                        }
                    }
                }
            }
        }

        // Boundary value (h = 0) and slope (dh/dn = bg) penalties.
        let w_slope = LAMBDA * dx.min(dy).powi(2);
        for k in 0..bp.len() {
            let (ids, val, rx, ry) = fld.eval_basis(bp[k]);
            for &id in &ids {
                active[id] = true;
            }
            for r in 0..16 {
                for c in 0..=r {
                    add_sym(&mut band, ids[r], ids[c], LAMBDA * val[r] * val[c]);
                }
            }
            if !bfree[k] {
                let mut rn = [0.0; 16];
                for r in 0..16 {
                    rn[r] = rx[r] * bn[k].x + ry[r] * bn[k].y;
                }
                for r in 0..16 {
                    g_vec[ids[r]] += w_slope * rn[r] * bg[k];
                    for c in 0..=r {
                        add_sym(&mut band, ids[r], ids[c], w_slope * rn[r] * rn[c]);
                    }
                }
            }
        }

        // Ghost penalty on cells touching any active DOF + identity on inactive DOFs.
        for i in 0..nc {
            for j in 0..nc {
                let mut ids = [0usize; 16];
                let mut any_act = false;
                let mut idx = 0;
                for a in 0..4 {
                    for b in 0..4 {
                        let id = (i + a) * np + (j + b);
                        ids[idx] = id;
                        any_act |= active[id];
                        idx += 1;
                    }
                }
                if any_act {
                    for r in 0..16 {
                        for c in 0..=r {
                            add_sym(&mut band, ids[r], ids[c], GHOST * scale * full[r][c]);
                        }
                    }
                }
            }
        }

        let mut trace = 0.0;
        let mut n_act = 0usize;
        for i in 0..n_dof {
            if active[i] {
                trace += band[i * stride];
                n_act += 1;
            } else {
                band[i * stride] = 1.0;
                f_vec[i] = 0.0;
                g_vec[i] = 0.0;
            }
        }
        let reg = 1e-12 * trace / (n_act.max(1) as f64);
        for i in 0..n_dof {
            if active[i] {
                band[i * stride] += reg;
            }
        }

        if !banded_cholesky_solve(n_dof, bw, &mut band, &mut [&mut f_vec, &mut g_vec]) {
            return Err(DomeError::new("domeFailed", "thin-plate linear solve failed"));
        }

        // Evaluate h1 and hg on interior points and normalize h1 so max |z1| == 1.
        let mut z1 = Vec::with_capacity(interior_pts.len());
        let mut zg = Vec::with_capacity(interior_pts.len());
        let mut z1_max = 0.0f64;
        for &p in &interior_pts {
            let (ids, val, _, _) = fld.eval_basis(p);
            let mut v1 = 0.0;
            let mut vg = 0.0;
            for r in 0..16 {
                v1 += f_vec[ids[r]] * val[r];
                vg += g_vec[ids[r]] * val[r];
            }
            z1_max = z1_max.max(v1.abs());
            z1.push(v1);
            zg.push(vg);
        }
        if z1_max < 1e-12 {
            return Err(DomeError::new("domeFailed", "degenerate height field"));
        }
        for v in &mut f_vec {
            *v /= z1_max;
        }
        for v in &mut z1 {
            *v /= z1_max;
        }
        fld.h1 = f_vec;
        fld.hg = g_vec;
        fld.z1 = z1;
        fld.zg = zg;
        fld.has_tangent_slope = max_target_deg > 1.0;
        Ok(fld)
    }

    fn coefficients(&self, height: f64, tangent: bool) -> Result<(f64, f64), DomeError> {
        let top = self.zg.iter().copied().fold(0.0f64, f64::max);
        // When G1 tangency is requested on sloped neighbours, scaling `hg` down by b < 1 breaks
        // G1 tangency and leaves a crease; refuse clearly instead of silently creasing.
        if tangent && self.has_tangent_slope && top > height * 1.02 {
            return Err(DomeError::new(
                "domeHeightTooSmall",
                format!(
                    "dome height ({height:.2} mm) is too small to stay tangent to adjacent sloped faces (needs at least {:.2} mm); increase height or turn off Tangent",
                    top
                ),
            ));
        }
        let b = if top > 0.0 { (height / top).min(1.0) } else { 1.0 };
        let mut lo = 0.0;
        let mut hi = 4.0 * height + 1.0;
        for _ in 0..50 {
            let a = 0.5 * (lo + hi);
            let peak = self
                .z1
                .iter()
                .zip(self.zg.iter())
                .map(|(&u, &v)| a * u + b * v)
                .fold(f64::NEG_INFINITY, f64::max);
            if peak > height {
                hi = a;
            } else {
                lo = a;
            }
        }
        Ok((0.5 * (lo + hi), b))
    }

    fn build_surface(&self, height: f64, sign: f64, tangent: bool) -> Result<BSplineSurface, DomeError> {
        let (a, b) = self.coefficients(height, tangent)?;
        let mut ctrl = Vec::with_capacity(self.np * self.np);
        for i in 0..self.np {
            let gx = self.org.x + self.dx * (i as f64 - 1.0);
            for j in 0..self.np {
                let gy = self.org.y + self.dy * (j as f64 - 1.0);
                let id = i * self.np + j;
                let h = sign * (a * self.h1[id] + b * self.hg[id]);
                ctrl.push(self.o + self.x * gx + self.y * gy + self.n * h);
            }
        }
        let ku: Vec<f64> = (0..(self.np + 4)).map(|k| self.org.x + self.dx * (k as f64 - 3.0)).collect();
        let kv: Vec<f64> = (0..(self.np + 4)).map(|k| self.org.y + self.dy * (k as f64 - 3.0)).collect();
        let u0 = ku[3];
        let u1 = ku[self.nc + 3];
        let v0 = kv[3];
        let v1 = kv[self.nc + 3];
        let raw = BSplineSurface::new(3, 3, ku, kv, self.np, self.np, ctrl, None)
            .map_err(|e| DomeError::new("domeFailed", e))?;
        clamp_cubic_bsurf(&raw, u0, u1, v0, v1).map_err(|e| DomeError::new("domeFailed", e))
    }

    fn boundary_gap(&self, surf: &BSplineSurface, body: &Body, face: FaceId) -> f64 {
        let mut worst = 0.0f64;
        for &lp in &body.face(face).loops {
            for &co in &body.loops[lp.idx()].coedges {
                let ed = body.edge(body.coedge(co).edge);
                for i in 0..=16 {
                    let t = ed.t0 + (ed.t1 - ed.t0) * (i as f64 / 16.0);
                    let p = ed.curve.eval(t);
                    let uv = self.to2(p);
                    let q = surf.eval(uv.x, uv.y);
                    worst = worst.max((q - p).len());
                }
            }
        }
        worst
    }
}

/// Project a 3D edge curve lying in plane `(o, x, y)` into a 2D `Curve2` in the height-field's
/// `(u, v)` parameter space.
fn project_edge_pcurve(c: &Curve, o: Vec3, x: Vec3, y: Vec3) -> Option<Curve2> {
    let to2 = |p: Vec3| Vec2::new((p - o).dot(x), (p - o).dot(y));
    let dir2 = |v: Vec3| Vec2::new(v.dot(x), v.dot(y));
    match c {
        Curve::Line { o: lo, d } => Some(Curve2::Line { o: to2(*lo), d: dir2(*d) }),
        Curve::Circle { frame, r } => {
            let n = x.cross(y);
            let ccw = frame.z.dot(n) >= 0.0;
            Some(Curve2::Circle { c: to2(frame.o), x: dir2(frame.x).normalize(), r: *r, ccw })
        }
        _ => None,
    }
}

/// Validate that a dome result is topologically valid, non-self-intersecting, preserves lump count,
/// and moves volume in the requested direction.
fn check_dome_result(base: &Body, out: &Body, flip: bool, tol: f64) -> Result<(), DomeError> {
    let errs = ck_check::validate(out, tol);
    if !errs.is_empty() {
        return Err(DomeError::new("domeFailed", format!("validation failed: {:?}", errs[0])));
    }
    if out.num_lumps() != base.num_lumps() {
        return Err(DomeError::new(
            "domeSelfIntersects",
            "dome breaks through the body; reduce the height",
        ));
    }
    let v0 = ck_topo::mass::signed_volume(base, &base.face_ids().collect::<Vec<_>>());
    let v1 = ck_topo::mass::signed_volume(out, &out.face_ids().collect::<Vec<_>>());
    if !v1.is_finite() || v1 <= 0.0 {
        return Err(DomeError::new("domeSelfIntersects", "dome inverted or eliminated the body; reduce the height"));
    }
    if flip && v1 >= v0 {
        return Err(DomeError::new("domeSelfIntersects", "inward dome did not remove volume; reduce the height"));
    }
    if !flip && v1 <= v0 {
        return Err(DomeError::new("domeSelfIntersects", "outward dome did not add volume; reduce the height"));
    }
    if let Some(issue) = ck_check::cross::self_crossing(out) {
        return Err(DomeError::new(
            "domeSelfIntersects",
            format!("dome intersects another face of the body ({}); reduce the height", issue.code),
        ));
    }
    Ok(())
}

/// Build the smooth thin-plate B-spline dome and replace `face` directly in `body`.
fn build_smooth_dome(body: &Body, face: FaceId, opts: &DomeOpts, feat_id: &str, tol: f64) -> Result<Body, DomeError> {
    let sign = if opts.flip { -1.0 } else { 1.0 };
    // Enforce a world-position-invariant boundary gap limit (100 * tol = 1e-4 mm)
    // so acceptance never depends on where the part sits relative to the world origin.
    let gap_lim = (100.0 * tol).min(GAP_OK);
    let mut best: Option<(HeightField, BSplineSurface, f64)> = None;
    for &cells in &CELLS {
        let fld = HeightField::solve(body, face, cells, opts.tangent)?;
        if opts.flip && opts.tangent && fld.has_tangent_slope {
            return Err(DomeError::new(
                "domeUnsupported",
                "cannot make a tangent inward dome on faces sloping outward; turn off Tangent or Flip",
            ));
        }
        let surf = fld.build_surface(opts.height, sign, opts.tangent)?;
        let gap = fld.boundary_gap(&surf, body, face);
        best = Some((fld, surf, gap));
        if gap <= gap_lim {
            break;
        }
    }
    let (fld, surf, gap) = best.unwrap();
    if gap > gap_lim {
        return Err(DomeError::new(
            "domeFailed",
            format!("dome boundary could not be fitted tightly enough (gap {gap:.2e} mm); reduce height or simplify face"),
        ));
    }

    let mut out = body.clone();
    out.faces[face.idx()].surface = Surface::BSpline(Box::new(surf));
    out.faces[face.idx()].sense = true;
    out.faces[face.idx()].name = FaceName::cap(feat_id, 0, None);
    for &lp in &out.faces[face.idx()].loops.clone() {
        for &co in &out.loops[lp.idx()].coedges.clone() {
            let e = out.coedge(co).edge;
            let pc = project_edge_pcurve(&out.edge(e).curve, fld.o, fld.x, fld.y);
            out.coedges[co.idx()].pcurve = pc;
        }
    }
    if opts.tangent && fld.has_tangent_slope {
        let g1_err = tangent_error_deg_with_base(&out, face, fld.n);
        if g1_err > 6.0 {
            return Err(DomeError::new(
                "domeHeightTooSmall",
                format!("dome could not stay tangent to adjacent sloped faces ({g1_err:.1} deg crease); increase height or turn off Tangent"),
            ));
        }
    }
    check_dome_result(body, &out, opts.flip, tol)?;
    Ok(out)
}

/// Check whether `face` qualifies for an elliptical bullet dome:
/// single outer loop, star-shaped around centroid `c`, and every adjacent wall is steep (`>= 30 deg`).
fn can_ellipse(body: &Body, face: FaceId) -> Option<Vec3> {
    if body.face(face).loops.len() != 1 {
        return None;
    }
    let (c, _, _, n) = planar_frame(body, face)?;
    let cos_wall = WALL_DEG.to_radians().cos();
    let (lo, hi) = body.bbox_of_faces(&[face]);
    let size = (hi - lo).len().max(1e-6);
    let mut pos = 0usize;
    let mut neg = 0usize;
    let outer = body.face(face).loops[0];
    for &co in &body.loops[outer.idx()].coedges {
        let e = body.coedge(co).edge;
        let nb = neighbor_face(body, e, face)?;
        let ed = body.edge(e);
        let rev = body.coedge(co).rev;
        for i in 0..=12 {
            let t = ed.t0 + (ed.t1 - ed.t0) * (i as f64 / 12.0);
            let p = ed.curve.eval(t);
            let m = face_outward_normal_at(body, nb, p)?;
            if m.dot(n).abs() > cos_wall {
                return None;
            }
            let mut tan = ed.curve.deriv(t);
            if rev {
                tan = -tan;
            }
            let turn = (p - c).cross(tan).dot(n);
            if turn > 1e-6 * size {
                pos += 1;
            } else if turn < -1e-6 * size {
                neg += 1;
            } else {
                return None;
            }
        }
    }
    if pos == 0 || neg == 0 {
        Some(c)
    } else {
        None
    }
}

/// Convert one smooth segment of an edge into rational quadratic NURBS poles and weights `(P, W, deg, knots)`.
fn edge_to_nurbs_spans(ed: &ck_topo::body::Edge, rev: bool) -> Vec<(Vec<Vec3>, Vec<f64>, usize, Vec<f64>, f64, f64)> {
    let (t0, t1) = (ed.t0, ed.t1);
    match ed.curve {
        Curve::Line { .. } => {
            let p0 = ed.curve.eval(if rev { t1 } else { t0 });
            let p1 = ed.curve.eval(if rev { t0 } else { t1 });
            vec![(vec![p0, p1], vec![1.0, 1.0], 1, vec![0.0, 0.0, 1.0, 1.0], t0, t1)]
        }
        Curve::Circle { frame, r } => {
            let sweep = (t1 - t0).abs();
            let n_arc = ((sweep / FRAC_PI_2).ceil() as usize).max(1);
            let mut out = Vec::with_capacity(n_arc);
            for k in 0..n_arc {
                let a = t0 + (t1 - t0) * (k as f64 / n_arc as f64);
                let b = t0 + (t1 - t0) * ((k + 1) as f64 / n_arc as f64);
                let (sa, sb) = if rev { (b, a) } else { (a, b) };
                let d_ang = (sb - sa).abs();
                let mid_ang = 0.5 * (sa + sb);
                let p0 = frame.o + (frame.x * sa.cos() + frame.y * sa.sin()) * r;
                let p2 = frame.o + (frame.x * sb.cos() + frame.y * sb.sin()) * r;
                let w1 = (0.5 * d_ang).cos();
                let p1 = frame.o + (frame.x * mid_ang.cos() + frame.y * mid_ang.sin()) * (r / w1);
                out.push((
                    vec![p0, p1, p2],
                    vec![1.0, w1, 1.0],
                    2,
                    vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                    sa,
                    sb,
                ));
            }
            out
        }
        _ => {
            // Fallback: linear polyline approximation for other curve types.
            let p0 = ed.curve.eval(if rev { t1 } else { t0 });
            let p1 = ed.curve.eval(if rev { t0 } else { t1 });
            vec![(vec![p0, p1], vec![1.0, 1.0], 1, vec![0.0, 0.0, 1.0, 1.0], t0, t1)]
        }
    }
}

/// Build an exact rational quadratic NURBS elliptical bullet dome on `face`, knit into a solid tool,
/// and boolean-apply to `body`.
fn build_elliptical_dome(body: &Body, face: FaceId, center: Vec3, opts: &DomeOpts, feat_id: &str, tol: f64) -> Result<Body, DomeError> {
    let n = body.planar_normal(face).normalize();
    let sign = if opts.flip { -1.0 } else { 1.0 };
    let apex = center + n * (sign * opts.height);
    let outer = body.face(face).loops[0];
    let coedges = &body.loops[outer.idx()].coedges;

    // Precompute wall-intersection corner rise directions so adjacent patches share exact ridges.
    let mut corner_dirs: Vec<Vec3> = Vec::with_capacity(coedges.len());
    for i in 0..coedges.len() {
        let co_prev = coedges[(i + coedges.len() - 1) % coedges.len()];
        let co_curr = coedges[i];
        let e_prev = body.coedge(co_prev).edge;
        let e_curr = body.coedge(co_curr).edge;
        let v_pos = body.vertex(body.coedge_start(co_curr)).p;
        let f_prev = neighbor_face(body, e_prev, face)
            .ok_or_else(|| DomeError::new("domeFailed", "open boundary edge"))?;
        let f_curr = neighbor_face(body, e_curr, face)
            .ok_or_else(|| DomeError::new("domeFailed", "open boundary edge"))?;
        let m1 = face_outward_normal_at(body, f_prev, v_pos)
            .ok_or_else(|| DomeError::new("domeFailed", "wall normal"))?;
        let m2 = face_outward_normal_at(body, f_curr, v_pos)
            .ok_or_else(|| DomeError::new("domeFailed", "wall normal"))?;
        let d = if m1.cross(m2).len() > (1.0_f64).to_radians().sin() {
            let x = m1.cross(m2);
            let dn = x.dot(n);
            if dn.abs() < 1e-9 { n } else { x * (1.0 / dn) }
        } else {
            // Tangent join: rise straight along the shared wall tangent in the plane perpendicular to the edge.
            let t = body.edge(e_curr).curve.deriv(if body.coedge(co_curr).rev {
                body.edge(e_curr).t1
            } else {
                body.edge(e_curr).t0
            });
            let x = m2.cross(t);
            let dn = x.dot(n);
            if dn.abs() < 1e-9 { n } else { x * (1.0 / dn) }
        };
        corner_dirs.push(d);
    }

    let mut patches: Vec<BSplineSurface> = Vec::new();
    for (ci, &co) in coedges.iter().enumerate() {
        let e = body.coedge(co).edge;
        let nb = neighbor_face(body, e, face)
            .ok_or_else(|| DomeError::new("domeFailed", "open boundary edge"))?;
        let ed = body.edge(e);
        let rev = body.coedge(co).rev;
        let c0 = corner_dirs[ci];
        let c1 = corner_dirs[(ci + 1) % coedges.len()];
        let spans = edge_to_nurbs_spans(ed, rev);
        let n_spans = spans.len();

        for (si, (poles_v, weights_v, deg_v, knots_v, sa, sb)) in spans.into_iter().enumerate() {
            let nv = poles_v.len();
            let mut mid = Vec::with_capacity(nv);
            for j in 0..nv {
                // Parameter fraction along the full coedge.
                let frac_span = if nv > 1 { j as f64 / (nv - 1) as f64 } else { 0.0 };
                let frac_edge = (si as f64 + frac_span) / n_spans as f64;
                let t_eval = sa + (sb - sa) * frac_span;
                let p_on = ed.curve.eval(t_eval);
                let mut tan = ed.curve.deriv(t_eval);
                if rev {
                    tan = -tan;
                }
                let m = face_outward_normal_at(body, nb, p_on)
                    .ok_or_else(|| DomeError::new("domeFailed", "wall normal"))?;
                let wall_up = {
                    let x = m.cross(tan);
                    let dn = x.dot(n);
                    if dn.abs() < 1e-9 { n } else { x * (1.0 / dn) }
                };
                // Blend corner directions linearly across the edge and project back onto wall tangent plane.
                let d_blend = if j == 0 && si == 0 {
                    c0
                } else if j == nv - 1 && si + 1 == n_spans {
                    c1
                } else {
                    let d = wall_up * (1.0 - frac_edge) + wall_up * frac_edge;
                    let d = d - m * d.dot(m);
                    let dn = d.dot(n);
                    if dn.abs() < 1e-9 { wall_up } else { d * (1.0 / dn) }
                };
                let q = poles_v[j] + d_blend * (sign * opts.height);
                if (q - apex).dot(poles_v[j] - center) <= 0.0 {
                    return Err(DomeError::new("domeFailed", "wall passes the centre"));
                }
                mid.push(q);
            }

            // Assemble 3 x nv rational quadratic x deg_v BSplineSurface:
            // u = 0: rim edge, u = 0.5: wall-tangent middle row (weight 1/sqrt(2)), u = 1: apex.
            let mut ctrl = Vec::with_capacity(3 * nv);
            let mut wts = Vec::with_capacity(3 * nv);
            for j in 0..nv {
                ctrl.push(poles_v[j]);
                wts.push(weights_v[j]);
            }
            for j in 0..nv {
                ctrl.push(mid[j]);
                wts.push(weights_v[j] * FRAC_1_SQRT_2);
            }
            for j in 0..nv {
                ctrl.push(apex);
                wts.push(weights_v[j]);
            }
            let surf = BSplineSurface::new(
                2,
                deg_v,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                knots_v,
                3,
                nv,
                ctrl,
                Some(wts),
            )
            .map_err(|e| DomeError::new("domeFailed", e))?;
            patches.push(surf);
        }
    }

    // Build the closed elliptical dome tool solid directly with shared rim/meridian edges and a
    // single shared apex vertex (avoids degenerate u=1 edges and knit mismatches).
    let m_patches = patches.len();
    if m_patches == 0 {
        return Err(DomeError::new("domeFailed", "no elliptical patches"));
    }
    let mut tool = Body::new();
    let lump = tool.add_lump();
    let shell = tool.add_shell(lump);
    let v_apex = tool.add_vertex(apex);
    let v_rim: Vec<VertexId> = patches.iter().map(|s| tool.add_vertex(s.eval(0.0, 0.0))).collect();
    let mut e_rim: Vec<EdgeId> = Vec::with_capacity(m_patches);
    let mut e_mer: Vec<EdgeId> = Vec::with_capacity(m_patches);
    for k in 0..m_patches {
        let kn = (k + 1) % m_patches;
        let rim_cv = patches[k].iso_u(0.0);
        let mer_cv = patches[k].iso_v(0.0);
        e_rim.push(tool.add_edge(Curve::BSpline(rim_cv), 0.0, 1.0, v_rim[k], v_rim[kn]));
        e_mer.push(tool.add_edge(Curve::BSpline(mer_cv), 0.0, 1.0, v_rim[k], v_apex));
    }

    // Add each dome patch face with a 3-edge loop: rim[k] (0->1) -> mer[k+1] (0->1) -> mer[k] (1->0).
    for (k, surf) in patches.iter().enumerate() {
        let kn = (k + 1) % m_patches;
        // Check outward normal orientation at patch midpoint (0.5, 0.5).
        let p_mid = surf.eval(0.5, 0.5);
        let s_nrm = surf.normal(0.5, 0.5);
        let out_dir = (p_mid - center) + n * (sign * opts.height);
        let sense = s_nrm.dot(out_dir) >= 0.0;
        let f_id = tool.add_face(
            shell,
            Surface::BSpline(Box::new(surf.clone())),
            sense,
            FaceName::cap(feat_id, k as u32, None),
        );
        let lp = tool.add_loop(f_id);
        // If `sense` is true, CCW loop in (u, v) has `u x v` outward. On our surface, `u` goes
        // from rim to apex and `v` goes along `rim[k]` (CCW around `n`), so `du x dv` points INWARD
        // when `sign > 0`! Thus when `sense` is false (normal flipped to outward), loop order
        // `rim[k] -> mer[kn] -> mer[k](rev)` is CCW around outward normal.
        let (c0, c1, c2) = if !sense {
            ((e_rim[k], false), (e_mer[kn], false), (e_mer[k], true))
        } else {
            ((e_mer[k], false), (e_mer[kn], true), (e_rim[k], true))
        };
        tool.add_coedge(lp, c0.0, c0.1, None);
        tool.add_coedge(lp, c1.0, c1.1, None);
        tool.add_coedge(lp, c2.0, c2.1, None);
    }

    // Add the planar base closing cap with the exact same `e_rim` edges (reversed relative to patches).
    let cap_n = if sign > 0.0 { -n } else { n };
    let cap_frame = Frame::from_normal(center, cap_n);
    let f_cap = tool.add_face(shell, Surface::Plane { frame: cap_frame }, true, FaceName::side(feat_id, "cap"));
    let lp_cap = tool.add_loop(f_cap);
    // Match opposite orientation to the patch rim coedges so every rim edge has 1 forward + 1 rev coedge.
    let patch_rim_rev = {
        let p_mid = patches[0].eval(0.5, 0.5);
        let s_nrm = patches[0].normal(0.5, 0.5);
        let out_dir = (p_mid - center) + n * (sign * opts.height);
        s_nrm.dot(out_dir) >= 0.0
    };
    if !patch_rim_rev {
        // Patches used `e_rim[k]` forward -> cap uses `e_rim[k]` reversed in reverse order.
        for k in (0..m_patches).rev() {
            tool.add_coedge(lp_cap, e_rim[k], true, None);
        }
    } else {
        // Patches used `e_rim[k]` reversed -> cap uses `e_rim[k]` forward in forward order.
        for k in 0..m_patches {
            tool.add_coedge(lp_cap, e_rim[k], false, None);
        }
    }

    // Ensure positive volume on the dome tool solid.
    let v_tool = ck_topo::mass::signed_volume(&tool, &tool.face_ids().collect::<Vec<_>>());
    if v_tool < 0.0 {
        for f in tool.face_ids().collect::<Vec<_>>() {
            tool.faces[f.idx()].sense = !tool.faces[f.idx()].sense;
        }
    }

    let op = if opts.flip { Op::Cut } else { Op::Union };
    let res = boolean(body, &tool, op, tol)
        .map_err(|e| DomeError::new("domeFailed", format!("elliptical boolean: {e:?}")))?;
    let out = res.body;
    check_dome_result(body, &out, opts.flip, tol)?;
    Ok(out)
}

/// Apply a dome of height `opts.height` onto planar face `face_name` of `body`.
pub fn dome(body: &Body, face_name: &str, opts: &DomeOpts, feat_id: &str, tol: f64) -> Result<Body, DomeError> {
    if !(opts.height >= 1e-4 && opts.height.is_finite()) {
        return Err(DomeError::new("invalidValue", "dome height must be at least 0.0001 mm and finite"));
    }
    let face = body
        .face_ids()
        .find(|&f| body.face_id_str(f) == face_name)
        .ok_or_else(|| DomeError::new("missingReference", format!("face {face_name} not found")))?;
    if !matches!(body.face(face).surface, Surface::Plane { .. }) {
        return Err(DomeError::new("domeUnsupported", "dome requires a planar face"));
    }
    let (flo, fhi) = body.bbox_of_faces(&[face]);
    let face_diag = (fhi - flo).len();
    if !(face_diag > 1e-4) || opts.height > face_diag * 1e3 {
        return Err(DomeError::new("invalidValue", "dome height is out of range for this face"));
    }

    // Elliptical inward dishes on steep walls carve a zero-thickness knife-edge rim that breaks
    // downstream shell and fillet operations: refuse explicit elliptical+flip and use smooth in auto.
    let want_elliptical = match opts.elliptical {
        Some(true) => {
            if opts.flip {
                return Err(DomeError::new(
                    "domeUnsupported",
                    "elliptical inward dish would leave a zero-thickness rim on steep walls; use smooth dome (elliptical: false)",
                ));
            }
            let c = can_ellipse(body, face).ok_or_else(|| {
                DomeError::new("domeUnsupported", "elliptical dome requires a single star-shaped loop with steep (>= 30 deg) walls")
            })?;
            Some(c)
        }
        Some(false) => None,
        None => {
            if opts.tangent && !opts.flip {
                can_ellipse(body, face)
            } else {
                None
            }
        }
    };

    if let Some(center) = want_elliptical {
        match build_elliptical_dome(body, face, center, opts, feat_id, tol) {
            Ok(out) => return Ok(out),
            Err(e) if opts.elliptical == Some(true) || e.code == "domeSelfIntersects" => return Err(e),
            Err(_) => {
                // Auto fallback to smooth thin-plate B-spline dome if elliptical wall passes center
                // or boolean fails on a complex neighbor.
            }
        }
    }

    build_smooth_dome(body, face, opts, feat_id, tol)
}

/// Measure worst G1 tangent angle error (in degrees) along non-steep (`<= 60 deg`) boundary edges
/// of `dome_face`, relative to `n_ref` (the original planar face normal).
fn tangent_error_deg_with_base(body: &Body, dome_face: FaceId, n_ref: Vec3) -> f64 {
    let mut worst = 0.0f64;
    let cos_free = FREE_DEG.to_radians().cos();
    for &lp in &body.face(dome_face).loops {
        for &co in &body.loops[lp.idx()].coedges {
            let e = body.coedge(co).edge;
            let Some(nb) = neighbor_face(body, e, dome_face) else { continue };
            let ed = body.edge(e);
            // Sample interior of each edge (skip endpoints near sharp corners where slope tapers).
            for i in 2..9 {
                let t = ed.t0 + (ed.t1 - ed.t0) * (i as f64 / 10.0);
                let p = ed.curve.eval(t);
                let Some(m1) = face_outward_normal_at(body, dome_face, p) else { continue };
                let Some(m2) = face_outward_normal_at(body, nb, p) else { continue };
                if m2.dot(n_ref).abs() < cos_free {
                    continue;
                }
                let ang = m1.dot(m2).clamp(-1.0, 1.0).acos().to_degrees();
                worst = worst.max(ang);
            }
        }
    }
    worst
}

/// Measure worst G1 tangent angle error (in degrees) along non-steep (`<= 60 deg`) boundary edges
/// of `dome_face`.
pub fn tangent_error_deg(body: &Body, dome_face: FaceId) -> f64 {
    // Estimate base normal from the outer loop's boundary vertices via Newell's method.
    let mut pts = Vec::new();
    if let Some(&outer) = body.face(dome_face).loops.first() {
        for &co in &body.loops[outer.idx()].coedges {
            let ed = body.edge(body.coedge(co).edge);
            let t = if body.coedge(co).rev { ed.t1 } else { ed.t0 };
            pts.push(ed.curve.eval(t));
        }
    }
    let mut n = Vec3::ZERO;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    let n_ref = n.try_normalize().unwrap_or(Vec3::Z);
    tangent_error_deg_with_base(body, dome_face, n_ref)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ck_geom::Frame;
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    use std::f64::consts::PI;

    fn box_body(w: f64, d: f64, h: f64) -> Body {
        let pts = [Vec2::new(0.0, 0.0), Vec2::new(w, 0.0), Vec2::new(w, d), Vec2::new(0.0, d)];
        let tags = ["e0", "e1", "e2", "e3"];
        let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], pts[i], pts[(i + 1) % 4])).collect());
        extrude("F1", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts::blind(h)).unwrap()
    }

    fn cyl_body(r: f64, h: f64) -> Body {
        let lp = ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::ZERO, r)]);
        extrude("F1", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts::blind(h)).unwrap()
    }

    #[test]
    fn smooth_dome_on_box_and_with_hole() {
        let b = box_body(60.0, 40.0, 15.0);
        let v0 = ck_topo::mass::signed_volume(&b, &b.face_ids().collect::<Vec<_>>());
        let opts = DomeOpts { height: 6.0, flip: false, tangent: false, elliptical: Some(false) };
        let out = dome(&b, "F1.C1", &opts, "D1", 1e-6).unwrap();
        let v1 = ck_topo::mass::signed_volume(&out, &out.face_ids().collect::<Vec<_>>());
        assert!(v1 > v0 + 3000.0, "expected dome volume added, got {}", v1 - v0);

        // Concave dish (flip: true)
        let dish = dome(&b, "F1.C1", &DomeOpts { height: 4.0, flip: true, tangent: false, elliptical: Some(false) }, "D2", 1e-6).unwrap();
        let v_dish = ck_topo::mass::signed_volume(&dish, &dish.face_ids().collect::<Vec<_>>());
        assert!(v_dish < v0 - 1500.0, "expected dish volume removed, got {}", v0 - v_dish);

        // Box with a through-hole on top face: smooth dome preserves hole cleanly!
        let outer = ProfileLoop::new(vec![
            ProfileSeg::line("e0", Vec2::new(-30.0, -20.0), Vec2::new(30.0, -20.0)),
            ProfileSeg::line("e1", Vec2::new(30.0, -20.0), Vec2::new(30.0, 20.0)),
            ProfileSeg::line("e2", Vec2::new(30.0, 20.0), Vec2::new(-30.0, 20.0)),
            ProfileSeg::line("e3", Vec2::new(-30.0, 20.0), Vec2::new(-30.0, -20.0)),
        ]);
        let hole = ProfileLoop::new(vec![ProfileSeg {
            tag: "h".into(),
            curve: Curve2::Circle { c: Vec2::ZERO, x: Vec2::X, r: 8.0, ccw: false },
            t0: 0.0,
            t1: 2.0 * PI,
            rev: false,
        }]);
        let b_hole = extrude("F1", &Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![hole] }]), ExtrudeOpts::blind(15.0)).unwrap();
        let vh0 = ck_topo::mass::signed_volume(&b_hole, &b_hole.face_ids().collect::<Vec<_>>());
        let out_hole = dome(&b_hole, "F1.C1", &DomeOpts { height: 5.0, flip: false, tangent: true, elliptical: None }, "D3", 1e-6).unwrap();
        let vh1 = ck_topo::mass::signed_volume(&out_hole, &out_hole.face_ids().collect::<Vec<_>>());
        assert!(vh1 > vh0 + 1500.0, "expected holed dome volume added, got {}", vh1 - vh0);
    }

    #[test]
    fn elliptical_bullet_dome_on_cylinder_exact_volume() {
        // Cylinder r = 20, h = 15 with elliptical bullet dome of height 10:
        // Exact half-ellipsoid volume = (2/3) * pi * r^2 * height = (2/3) * pi * 400 * 10 = 8377.5804 mm^3!
        let c = cyl_body(20.0, 15.0);
        let v0 = ck_topo::mass::signed_volume(&c, &c.face_ids().collect::<Vec<_>>());
        let out = dome(&c, "F1.C1", &DomeOpts { height: 10.0, flip: false, tangent: true, elliptical: Some(true) }, "D1", 1e-6).unwrap();
        let v1 = ck_topo::mass::signed_volume(&out, &out.face_ids().collect::<Vec<_>>());
        let expected = (2.0 / 3.0) * PI * 400.0 * 10.0;
        assert!((v1 - v0 - expected).abs() < 5e-3 * expected, "elliptical dome added {} vs expected {}", v1 - v0, expected);
    }
}
