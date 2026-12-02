//! Tangent-continuous (G1) corner patch of the setback vertex blend: three fillets that meet at a vertex of three planar
//! faces, with different radii or a setback larger than the rolling ball's (see [`super::corner::setback_corner_tool`]).
//!
//! Each fillet `i` (edge `i`, between the faces `j = i + 1` and `k = i + 2`, mod 3) stops on the plane square to its edge
//! at the setback; its end arc runs from `a_ij[i]` (on face `j`) to `a_ik[i]` (on face `k`). On face `j` a straight chord
//! joins the end of fillet `k`, `a_ik[k]`, to `a_ij[i]`. Arcs and chords close a hexagon; the patch fills it.
//!
//! A hexagon has no regular four-sided parametrisation (its corners would put creases into a single tensor-product
//! patch), so it is split into three four-sided pieces about a centre `C` by seams from `C` to the three vertices
//! `a_ik[i]`. Piece `i` is bounded by the chord on face `j` (`v = 0`), arc `i` (`u = 1`), seam `i` (`v = 1`) and seam
//! `k` (`u = 0`). Every piece is a bicubically blended Coons patch carrying the positions and the cross-boundary
//! derivatives of its four sides, with Gregory's rational twist terms so the corners need no twist compatibility
//! (J. A. Gregory, "Smooth interpolation without twist constraints", in Computer Aided Geometric Design, Barnhill and
//! Riesenfeld (eds.), Academic Press 1974; the boolean-sum form as in Barnhill, Brown and Klucewicz, "A new twist in
//! computer aided geometric design", CGIP 8, 1978). Written from those formulas; no code from another kernel.
//!
//! The cross-boundary derivatives are chosen in the tangent planes of the neighbours:
//!
//! * along a chord: in the face's plane (the patch leaves the face tangentially);
//! * along an arc: in the cylinder's tangent plane, spanned by the edge direction and the arc's tangent;
//! * along a seam: in one tangent-plane field shared by the two pieces that meet there (normal turning from the face
//!   normal at `a_ik[i]` to the centre normal at `C`), so the pieces join tangentially.
//!
//! At every corner the derivative data of the two sides agree (each cross-derivative field ends on the tangent of the
//! side it meets), which is what a first-order (G1) Coons patch needs; the twists are Gregory's. The continuous patch
//! is therefore G1 to the fillets, the faces and itself; each piece is then sampled and interpolated by a bicubic
//! B-spline surface, refined until the boundary and the normals along it are within tolerance (measured, see
//! [`G1Corner`]).

use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;

/// The hexagon of a setback corner (indices as in the module doc).
#[derive(Debug, Clone)]
pub struct Hexagon {
    /// Unit normals of the three faces; `n[i]` belongs to the face opposite edge `i` (the face edge `i` is not on).
    pub n: [Vec3; 3],
    /// Unit directions of the three edges away from the vertex.
    pub u: [Vec3; 3],
    /// Arc centres (on the fillets' axes, in the setback planes).
    pub c: [Vec3; 3],
    pub r: [f64; 3],
    /// End of fillet `i` on face `(i + 1) % 3`.
    pub a_ij: [Vec3; 3],
    /// End of fillet `i` on face `(i + 2) % 3`.
    pub a_ik: [Vec3; 3],
    /// The vertex.
    pub vp: Vec3,
    /// All three edges concave (the corner adds material).
    pub concave: bool,
}

/// The patch: three B-spline pieces and the seams between them.
#[derive(Debug, Clone)]
pub struct G1Corner {
    /// Piece `i`: `(u, v)` over `[0, 1]^2`, corners `(0,0) = a_ik[k]`, `(1,0) = a_ij[i]`, `(1,1) = a_ik[i]`,
    /// `(0,1) = C` (`k = (i + 2) % 3`).
    pub pieces: Vec<BSplineSurface>,
    /// Seam `i` from `a_ik[i]` (parameter 0) to the centre (1): the `u = 0` side of piece `i + 1` (exactly; the
    /// `v = 1` side of piece `i` runs the other way through the same points).
    pub seams: Vec<BSplineCurve>,
    pub centre: Vec3,
    /// Largest distance of a piece's side from the curve it stands for (sampled between the fitted points).
    pub boundary_dev: f64,
    /// Largest angle (radians) between a piece's normal and the neighbour's along the arcs, chords and seams.
    pub g1_angle: f64,
    /// Corners of piece `i` at uv (0,0), (1,0), (1,1), (0,1) (the last is the centre).
    pub corners: [[Vec3; 4]; 3],
    /// The end arc that is side `u = 1` of piece `i`: (centre, radius).
    pub arcs: [(Vec3, f64); 3],
    /// Where seam `i` starts (it runs to the centre).
    pub seam_start: [Vec3; 3],
    /// Side `v = 0` of piece `i`: the end curve on a face (rational quadratic, parameter as `u`), and that face's normal.
    pub face_curves: [BSplineCurve; 3],
    pub face_normals: [Vec3; 3],
}

fn unit(v: Vec3) -> Option<Vec3> {
    let l = v.len();
    (l.is_finite() && l > 1e-300).then(|| v * (1.0 / l))
}
fn rej(v: Vec3, n: Vec3) -> Vec3 {
    v - n * v.dot(n)
}
fn lerp(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    a * (1.0 - t) + b * t
}
fn h00(s: f64) -> f64 {
    (2.0 * s - 3.0) * s * s + 1.0
}
fn h01(s: f64) -> f64 {
    (3.0 - 2.0 * s) * s * s
}
fn h10(s: f64) -> f64 {
    ((s - 2.0) * s + 1.0) * s
}
fn h11(s: f64) -> f64 {
    (s - 1.0) * s * s
}
fn angle(a: Vec3, b: Vec3) -> f64 {
    let (la, lb) = (a.len(), b.len());
    if !(la > 0.0 && lb > 0.0) {
        return std::f64::consts::PI;
    }
    (a.dot(b) / (la * lb)).clamp(-1.0, 1.0).acos()
}

/// End arc of fillet `i`: `v` in `[0, 1]` from `a_ij[i]` to `a_ik[i]`, uniform in angle (the shorter way).
#[derive(Clone, Copy)]
struct Arc {
    c: Vec3,
    r: f64,
    ea: Vec3,
    eb: Vec3,
    th: f64,
}

impl Arc {
    fn new(c: Vec3, r: f64, a: Vec3, b: Vec3) -> Option<Arc> {
        let ea = unit(a - c)?;
        let eb0 = unit(b - c)?;
        let th = ea.dot(eb0).clamp(-1.0, 1.0).acos();
        if !(th > 1e-6 && th < std::f64::consts::PI - 1e-6) {
            return None;
        }
        let eb = unit(rej(eb0, ea))?;
        Some(Arc { c, r, ea, eb, th })
    }
    fn p(&self, v: f64) -> Vec3 {
        let a = self.th * v;
        self.c + (self.ea * a.cos() + self.eb * a.sin()) * self.r
    }
    fn d(&self, v: f64) -> Vec3 {
        let a = self.th * v;
        (self.eb * a.cos() - self.ea * a.sin()) * (self.r * self.th)
    }
}

/// End curve on a face: the rational quadratic from `a` through the control point `q` (where the two rounds' spring
/// lines on that face cross) to `b`, tangent to both spring lines, so the hexagon's corners are square (a straight chord
/// meets the arcs at a slant, and the Coons twists there cannot agree: the patch bulges past the face).
#[derive(Clone, Copy)]
struct Conic {
    a: Vec3,
    q: Vec3,
    b: Vec3,
    w: f64,
}

impl Conic {
    fn hom(&self, t: f64) -> (Vec3, f64, Vec3, f64) {
        let s = 1.0 - t;
        let (b0, b1, b2) = (s * s, 2.0 * s * t * self.w, t * t);
        let num = self.a * b0 + self.q * b1 + self.b * b2;
        let den = b0 + b1 + b2;
        let (d0, d1, d2) = (-2.0 * s, 2.0 * (s - t) * self.w, 2.0 * t);
        (num, den, self.a * d0 + self.q * d1 + self.b * d2, d0 + d1 + d2)
    }
    fn p(&self, t: f64) -> Vec3 {
        let (n, d, _, _) = self.hom(t);
        n * (1.0 / d)
    }
    fn d(&self, t: f64) -> Vec3 {
        let (n, d, dn, dd) = self.hom(t);
        (dn * d - n * dd) * (1.0 / (d * d))
    }
    fn curve(&self) -> BSplineCurve {
        BSplineCurve::new_rational(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![self.a, self.q, self.b], vec![1.0, self.w, 1.0]).expect("conic")
    }
}

/// Seam: cubic Bezier from `p0` to the centre.
#[derive(Clone)]
struct Seam {
    q: [Vec3; 4],
    /// Normal of the tangent plane at `p0` (the face's) and at the centre.
    n0: Vec3,
    n1: Vec3,
}

impl Seam {
    fn p(&self, t: f64) -> Vec3 {
        let s = 1.0 - t;
        self.q[0] * (s * s * s) + self.q[1] * (3.0 * s * s * t) + self.q[2] * (3.0 * s * t * t) + self.q[3] * (t * t * t)
    }
    fn d(&self, t: f64) -> Vec3 {
        let s = 1.0 - t;
        (self.q[1] - self.q[0]) * (3.0 * s * s) + (self.q[2] - self.q[1]) * (6.0 * s * t) + (self.q[3] - self.q[2]) * (3.0 * t * t)
    }
    /// Unit normal of the shared tangent-plane field at `t`, square to the seam.
    fn plane(&self, t: f64) -> Vec3 {
        let tg = unit(self.d(t)).unwrap_or(Vec3::ZERO);
        unit(rej(lerp(self.n0, self.n1, t), tg)).unwrap_or(self.n1)
    }
}

type F = Box<dyn Fn(f64) -> Vec3>;

/// The four sides of a piece and their cross derivatives (see [`coons_gregory`]).
struct Piece {
    b: F,
    t: F,
    l: F,
    r: F,
    db: F,
    dt: F,
    dl: F,
    dr: F,
}

const FD: f64 = 1e-4;

fn deriv(f: &F, s: f64) -> Vec3 {
    if s < 0.5 {
        (f(s) * -3.0 + f(s + FD) * 4.0 - f(s + 2.0 * FD)) * (0.5 / FD)
    } else {
        (f(s) * 3.0 - f(s - FD) * 4.0 + f(s - 2.0 * FD)) * (0.5 / FD)
    }
}

/// The cross-derivative field `f` with its length taken from the distance across the piece (`across`) away from the ends,
/// where it keeps its own (the corners need it). The lengths of the raw fields are those of the sides they end on (a long
/// arc next to a short chord), and a Hermite blend with a derivative much longer than the distance it spans overshoots:
/// the patch would bulge out past the face beside a chord. Directions are unchanged, so tangency is not affected.
fn sized(f: impl Fn(f64) -> Vec3 + 'static, across: impl Fn(f64) -> f64 + 'static) -> F {
    let (m0, m1) = (f(0.0).len(), f(1.0).len());
    let (g0, g1) = (across(0.0), across(1.0));
    Box::new(move |t: f64| {
        let v = f(t);
        let l = v.len();
        if !(l > 1e-300) {
            return v;
        }
        let w = |x: f64| (1.0 - x).powi(3) * (1.0 + 3.0 * x);
        let m = across(t) + (m0 - g0) * w(t) + (m1 - g1) * w(1.0 - t);
        v * (m / l)
    })
}

/// Bicubically blended Coons patch with Gregory's twists: interpolates the four sides and the cross derivatives
/// `db = S_v(u, 0)`, `dt = S_v(u, 1)`, `dl = S_u(0, v)`, `dr = S_u(1, v)`.
fn coons_gregory(pc: &Piece, u: f64, v: f64) -> Vec3 {
    let hu = [h00(u), h01(u), h10(u), h11(u)];
    let hv = [h00(v), h01(v), h10(v), h11(v)];
    let pu = (pc.l)(v) * hu[0] + (pc.r)(v) * hu[1] + (pc.dl)(v) * hu[2] + (pc.dr)(v) * hu[3];
    let pv = (pc.b)(u) * hv[0] + (pc.t)(u) * hv[1] + (pc.db)(u) * hv[2] + (pc.dt)(u) * hv[3];
    // corner data (a, b) in {0, 1}^2
    let pos = [[(pc.b)(0.0), (pc.t)(0.0)], [(pc.b)(1.0), (pc.t)(1.0)]];
    let su = [[(pc.dl)(0.0), (pc.dl)(1.0)], [(pc.dr)(0.0), (pc.dr)(1.0)]];
    let sv = [[(pc.db)(0.0), (pc.dt)(0.0)], [(pc.db)(1.0), (pc.dt)(1.0)]];
    // Gregory twists: near the side v = b the twist of the u-side data, near u = a that of the v-side data
    let dl_d = [deriv(&pc.dl, 0.0), deriv(&pc.dl, 1.0)];
    let dr_d = [deriv(&pc.dr, 0.0), deriv(&pc.dr, 1.0)];
    let db_d = [deriv(&pc.db, 0.0), deriv(&pc.db, 1.0)];
    let dt_d = [deriv(&pc.dt, 0.0), deriv(&pc.dt, 1.0)];
    let mut ptw = Vec3::ZERO;
    for a in 0..2 {
        for b in 0..2 {
            let du = if a == 0 { u } else { 1.0 - u };
            let dv = if b == 0 { v } else { 1.0 - v };
            let side_u = if a == 0 { dl_d[b] } else { dr_d[b] };
            let side_v = if b == 0 { db_d[a] } else { dt_d[a] };
            let tw = if du + dv > 1e-14 { (side_u * du + side_v * dv) * (1.0 / (du + dv)) } else { (side_u + side_v) * 0.5 };
            let (ha, hda) = (hu[a], hu[2 + a]);
            let (hb, hdb) = (hv[b], hv[2 + b]);
            ptw = ptw + pos[a][b] * (ha * hb) + su[a][b] * (hda * hb) + sv[a][b] * (ha * hdb) + tw * (hda * hdb);
        }
    }
    pu + pv - ptw
}

/// Why no patch.
fn fail(why: &str) -> String {
    format!("corner patch: {why}")
}

/// Build the G1 corner patch of `hx`. `tol` bounds the distance of the pieces' sides from their curves; the normals
/// along the sides are asked to agree within `ang_tol` radians (the best sampling found is returned when they do not,
/// and the caller decides from [`G1Corner::g1_angle`]).
pub fn g1_corner(hx: &Hexagon, tol: f64, ang_tol: f64) -> Result<G1Corner, String> {
    // the seams run from every other hexagon vertex: from the ends a_ik, or else (the same hexagon with the edges
    // numbered the other way round) from the ends a_ij; the first split whose patch stays inside the corner is taken
    let p = [0usize, 2, 1];
    let flipped = Hexagon {
        n: std::array::from_fn(|i| hx.n[p[i]]),
        u: std::array::from_fn(|i| hx.u[p[i]]),
        c: std::array::from_fn(|i| hx.c[p[i]]),
        r: std::array::from_fn(|i| hx.r[p[i]]),
        a_ij: std::array::from_fn(|i| hx.a_ik[p[i]]),
        a_ik: std::array::from_fn(|i| hx.a_ij[p[i]]),
        vp: hx.vp,
        concave: hx.concave,
    };
    // the centre sits on the ball of the mean radius (the rolling ball's own point for equal radii); where the radii
    // differ a lot a patch through it can bulge out past a face next to a chord, and a deeper centre is tried
    let mut why = vec![];
    for depth in CENTRE_DEPTHS {
        for h in [hx, &flipped] {
            match g1_corner_split(h, tol, ang_tol, depth) {
                Ok(c) => return Ok(c),
                Err(e) => why.push(e),
            }
        }
    }
    Err(why.join(" / "))
}

/// Depths of the centre tried, as multiples of the mean radius.
const CENTRE_DEPTHS: [f64; 4] = [1.0, 1.25, 1.5, 2.0];

fn g1_corner_split(hx: &Hexagon, tol: f64, ang_tol: f64, depth: f64) -> Result<G1Corner, String> {
    let arcs: Vec<Arc> = (0..3).map(|i| Arc::new(hx.c[i], hx.r[i], hx.a_ij[i], hx.a_ik[i]).ok_or_else(|| fail("degenerate end arc"))).collect::<Result<_, _>>()?;
    // the centre: on the ball of the mean radius, toward the vertex (the rolling ball's own point for equal radii)
    let rm = depth * (hx.r[0] + hx.r[1] + hx.r[2]) / 3.0;
    let sg = if hx.concave { 1.0 } else { -1.0 };
    let cm = crate::intersect::solve3(hx.n, [sg * rm, sg * rm, sg * rm]).map(|d| hx.vp + d).ok_or_else(|| fail("faces do not meet in a point"))?;
    let w = unit(hx.vp - cm).ok_or_else(|| fail("no centre direction"))?;
    let centre = cm + w * rm;
    // normals of the tangent planes, all on the side of `w`
    // end curves on the faces: piece i's runs on face (i + 1) from a_ik[i + 2] to a_ij[i]
    let mut conics = vec![];
    for i in 0..3 {
        let k = (i + 2) % 3;
        let (a, b, ua, ub) = (hx.a_ik[k], hx.a_ij[i], hx.u[k], hx.u[i]);
        // a + t ua = b + t' ub, least squares
        let (d, uu) = (b - a, ua.dot(ub));
        let den = 1.0 - uu * uu;
        if den.abs() < 1e-9 {
            return Err(fail("two spring lines on a face are parallel"));
        }
        let t = (d.dot(ua) - uu * d.dot(ub)) / den;
        let t2 = (uu * d.dot(ua) - d.dot(ub)) / den;
        let q = a + ua * t;
        if q.dist(b + ub * t2) > 1e-7 * (1.0 + q.len()) {
            return Err(fail("two spring lines on a face do not meet"));
        }
        // the rounds end past the crossing (the setback is larger than the spring lines' own corner)
        if !(t < -1e-6 && t2 < -1e-6) {
            return Err(fail("a round ends before its spring lines cross"));
        }
        let (da, db) = (unit(q - a).unwrap(), unit(b - q).unwrap());
        let turn = da.dot(db).clamp(-1.0, 1.0).acos();
        conics.push(Conic { a, q, b, w: (0.5 * turn).cos() });
    }
    let side = |n: Vec3| if n.dot(w) < 0.0 { -n } else { n };
    let nf: [Vec3; 3] = std::array::from_fn(|i| side(hx.n[i]));
    // seams
    let mut seams: Vec<Seam> = vec![];
    for s in 0..3 {
        let p0 = hx.a_ik[s];
        let face = (s + 2) % 3;
        // inside of the corner at a_ik[s]: back along arc s and along the chord of piece s + 1
        let back = unit(-arcs[s].d(1.0)).ok_or_else(|| fail("arc has no tangent"))?;
        let chord = unit(conics[(s + 1) % 3].d(0.0)).ok_or_else(|| fail("end curve has no tangent"))?;
        let d0 = unit(rej(back + chord, nf[face])).ok_or_else(|| fail("hexagon corner of 180 degrees"))?;
        if d0.dot(centre - p0) <= 0.0 {
            return Err(fail("the centre is outside the hexagon"));
        }
        let d1 = unit(rej(centre - p0, w)).ok_or_else(|| fail("a seam meets the centre square to its tangent plane"))?;
        // handles of a third of the span, shortened where a control point would lie past one of the faces (the seam then
        // stays inside the corner: a cubic's control polygon holds it)
        let f = centre.dist(p0) / 3.0;
        let inside = |p: Vec3, dir: Vec3, len: f64| -> f64 {
            let mut l = len;
            for g in 0..3 {
                let ng = hx.n[g] * if hx.concave { -1.0 } else { 1.0 };
                let (h0, dh) = (ng.dot(p - hx.vp), ng.dot(dir));
                if dh > 1e-12 {
                    l = l.min(0.9 * (-h0).max(0.0) / dh);
                }
            }
            l
        };
        let (f0, f1) = (inside(p0, d0, f).max(0.25 * f), inside(centre, -d1, f).max(0.1 * f));
        seams.push(Seam { q: [p0, p0 + d0 * f0, centre - d1 * f1, centre], n0: nf[face], n1: w });
    }
    let piece = |i: usize| -> Piece {
        let k = (i + 2) % 3;
        let (arc, si, sk) = (arcs[i], seams[i].clone(), seams[k].clone());
        let cn = conics[i];
        let (ch0, ch1) = (cn.d(0.0), cn.d(1.0));
        let ui = hx.u[i];
        // cross derivative along the arc: (alpha u_i + beta T) with the ends' coefficients interpolated
        let unit_t = move |v: f64| unit(arc.d(v)).unwrap_or(Vec3::ZERO);
        let e0 = ch1;
        let e1 = -si.d(0.0);
        let (al0, be0) = (e0.dot(ui), e0.dot(unit_t(0.0)));
        let (al1, be1) = (e1.dot(ui), e1.dot(unit_t(1.0)));
        let (sk_db, sk_dt, sk_dl, si_dt, si_dl) = (sk.clone(), sk.clone(), sk.clone(), si.clone(), si.clone());
        let (si_x, sk_x, si_y, sk_y) = (si.clone(), sk.clone(), si.clone(), sk.clone());
        // across the piece: from the chord to seam i (for the v-derivatives), from seam k to the arc (u-derivatives)
        let across_v = move |u: f64| (si_x.p(1.0 - u) - cn.p(u)).len();
        let across_u = move |v: f64| (arc.p(v) - sk_x.p(v)).len();
        let (across_v2, across_u2) = (across_v.clone(), across_u.clone());
        let db0 = move |u: f64| lerp(sk_db.d(0.0), arc.d(0.0), u);
        // the arc-tangent part dies away fast from both ends: at a hexagon corner it is the chord's slant across the arc,
        // and carried along the arc it lifts the patch over the face beside the chord (the twist there cannot match)
        let bump = |x: f64| (1.0 - x).powi(4) * (1.0 + 4.0 * x) * (1.0 - x).powi(2);
        let dr0 = move |v: f64| ui * (al0 + (al1 - al0) * v) + unit_t(v) * (be0 * bump(v) + be1 * bump(1.0 - v));
        let dt0 = move |u: f64| rej(lerp(sk_dt.d(1.0), arc.d(1.0), u), si_dt.plane(1.0 - u));
        let dl0 = move |v: f64| rej(lerp(ch0, -si_dl.d(1.0), v), sk_dl.plane(v));
        let _ = (&si_y, &sk_y);
        Piece {
            b: Box::new(move |u| cn.p(u)),
            t: Box::new(move |u| si.p(1.0 - u)),
            l: Box::new(move |v| sk.p(v)),
            r: Box::new(move |v| arc.p(v)),
            db: sized(db0, across_v),
            dr: sized(dr0, across_u),
            dt: sized(dt0, across_v2),
            dl: sized(dl0, across_u2),
        }
    };
    let pieces_data: Vec<Piece> = (0..3).map(piece).collect();

    // sample, fit, measure; refine
    let mut best: Option<G1Corner> = None;
    for &ns in &[17usize, 25, 33, 49, 65] {
        // samples crowd toward the corners (smootherstep spacing): next to a corner the Gregory twist bends the patch
        // fastest, and uniform samples leave the fitted normals there a few hundredths of a radian off
        let ts: Vec<f64> = (0..ns)
            .map(|j| {
                let x = j as f64 / (ns - 1) as f64;
                x * x * x * (10.0 + x * (6.0 * x - 15.0))
            })
            .collect();
        let mut surfs = vec![];
        for pc in &pieces_data {
            let mut grid = vec![vec![Vec3::ZERO; ns]; ns];
            for (a, &u) in ts.iter().enumerate() {
                for (b, &v) in ts.iter().enumerate() {
                    let p = coons_gregory(pc, u, v);
                    if !p.is_finite() {
                        return Err(fail("the patch is not finite"));
                    }
                    grid[a][b] = p;
                }
            }
            surfs.push(ck_geom::fit::grid_surface(&grid, &ts, &ts, 3, 3).map_err(|e| fail(&format!("fit: {e}")))?);
        }
        let (dev, ang) = measure(hx, &arcs, &seams, &surfs, &pieces_data, ns)?;
        // the patch stays behind the three faces (inside the corner the rounds cut it from)
        let mut out_by = 0.0f64;
        let mut at = (0usize, 0.0f64, 0.0f64, 0usize);
        for (pi, sf) in surfs.iter().enumerate() {
            for a in 0..=16 {
                for b in 0..=16 {
                    let p = sf.eval(a as f64 / 16.0, b as f64 / 16.0);
                    for f in 0..3 {
                        let d = hx.n[f].dot(p - hx.vp) * if hx.concave { -1.0 } else { 1.0 };
                        if d > out_by {
                            out_by = d;
                            at = (pi, a as f64 / 16.0, b as f64 / 16.0, f);
                        }
                    }
                }
            }
        }
        if std::env::var_os("CK_BLEND_DEBUG2").is_some() {
            eprintln!("g1 corner ns {ns}: beyond the faces by {out_by:.3e} at (piece, u, v, face) {at:?}");
        }
        if out_by > 1e-6 && std::env::var_os("CK_BLEND_DEBUG2").is_some() {
            let (pi, u, _, f) = at;
            let pc = &pieces_data[pi];
            let ng = hx.n[f] * if hx.concave { -1.0 } else { 1.0 };
            let h = |p: Vec3| ng.dot(p - hx.vp);
            eprintln!(
                "  piece {pi} u {u}: B {:.4} T {:.4} Db {:.4} Dt {:.4} |Db| {:.3} |Dt| {:.3} L(0) {:.4} R(0)... Dl'(0) n {:.4}",
                h(pc.b.as_ref()(u)), h((pc.t)(u)), ng.dot((pc.db)(u)), ng.dot((pc.dt)(u)), (pc.db)(u).len(), (pc.dt)(u).len(), h((pc.l)(0.0)), ng.dot((pc.dl)(0.0))
            );
            let prof: Vec<String> = (0..=8).map(|k| format!("{:.4}", h(coons_gregory(pc, u, k as f64 / 8.0)))).collect();
            eprintln!("  profile across v: {}", prof.join(" "));
            let prof: Vec<String> = (0..=8).map(|k| format!("{:.4}", h(coons_gregory(pc, k as f64 / 8.0, 0.125)))).collect();
            eprintln!("  profile along u at v 0.125: {}", prof.join(" "));
        }
        if out_by > 1e-6 {
            return Err(fail(&format!("the patch runs {out_by:.2e} past a face of the corner")));
        }
        let seam_curves: Vec<BSplineCurve> = (0..3).map(|s| surfs[(s + 1) % 3].iter_u0()).collect();
        let cand = G1Corner {
            pieces: surfs,
            seams: seam_curves,
            centre,
            boundary_dev: dev,
            g1_angle: ang,
            corners: std::array::from_fn(|i| [hx.a_ik[(i + 2) % 3], hx.a_ij[i], hx.a_ik[i], centre]),
            arcs: std::array::from_fn(|i| (hx.c[i], hx.r[i])),
            seam_start: hx.a_ik,
            face_curves: std::array::from_fn(|i| conics[i].curve()),
            face_normals: std::array::from_fn(|i| hx.n[(i + 1) % 3]),
        };
        let better = match &best {
            None => true,
            Some(b) => (dev <= tol && b.boundary_dev > tol) || ((dev <= tol) == (b.boundary_dev <= tol) && ang < b.g1_angle),
        };
        if better {
            best = Some(cand);
        }
        if dev <= tol && ang <= ang_tol {
            break;
        }
    }
    best.ok_or_else(|| fail("no sampling"))
}

trait IsoU0 {
    fn iter_u0(&self) -> BSplineCurve;
}
impl IsoU0 for BSplineSurface {
    /// The side `u = 0` (a curve in `v`).
    fn iter_u0(&self) -> BSplineCurve {
        let (u0, _) = self.domain().0;
        self.iso_u(u0)
    }
}

/// Boundary deviation and the largest normal angle along the sides: arcs against the cylinders, chords against the
/// faces, seams between the two pieces; sampled between the fitted points.
fn measure(hx: &Hexagon, arcs: &[Arc], seams: &[Seam], surfs: &[BSplineSurface], data: &[Piece], ns: usize) -> Result<(f64, f64), String> {
    let mut dev: f64 = 0.0;
    let mut ang: f64 = 0.0;
    let m = 2 * (ns - 1);
    let nrm = |s: &BSplineSurface, u: f64, v: f64| s.normal(u, v);
    let dbg = std::env::var_os("CK_BLEND_DEBUG2").is_some();
    let mut worst = [(0.0f64, 0.0f64, 0usize); 3];
    let mut note = |kind: usize, a: f64, t: f64, i: usize| {
        if a > worst[kind].0 {
            worst[kind] = (a, t, i);
        }
    };
    for i in 0..3 {
        let (j, s) = ((i + 1) % 3, &surfs[i]);
        let pc = &data[i];
        for q in 0..=m {
            let t = q as f64 / m as f64;
            // chord (v = 0) on face j
            dev = dev.max(s.eval(t, 0.0).dist((pc.b)(t)));
            let a = angle(nrm(s, t, 0.0), hx.n[j]).min(angle(nrm(s, t, 0.0), -hx.n[j]));
            note(0, a, t, i);
            ang = ang.max(a);
            // arc (u = 1) on cylinder i: its normal is the radial direction
            dev = dev.max(s.eval(1.0, t).dist(arcs[i].p(t)));
            let radial = arcs[i].p(t) - arcs[i].c;
            let a = angle(nrm(s, 1.0, t), radial).min(angle(nrm(s, 1.0, t), -radial));
            note(1, a, t, i);
            ang = ang.max(a);
            // seam i (v = 1 of piece i, u = 0 of piece i + 1)
            let o = &surfs[(i + 1) % 3];
            dev = dev.max(s.eval(t, 1.0).dist(seams[i].p(1.0 - t)));
            dev = dev.max(o.eval(0.0, 1.0 - t).dist(seams[i].p(1.0 - t)));
            if t > 1e-9 && t < 1.0 - 1e-9 {
                let (na, nb) = (nrm(s, t, 1.0), nrm(o, 0.0, 1.0 - t));
                let a = angle(na, nb).min(angle(na, -nb));
                note(2, a, t, i);
                ang = ang.max(a);
            }
        }
    }
    if dbg {
        eprintln!("g1 corner ns {ns}: worst (angle, t, piece) chord {:?} arc {:?} seam {:?}", worst[0], worst[1], worst[2]);
    }
    // every piece regular and on one side
    let mut sign = 0.0f64;
    for s in surfs {
        for a in 0..=8 {
            for b in 0..=8 {
                let (u, v) = (a as f64 / 8.0, b as f64 / 8.0);
                let d = s.derivs(u, v, 1);
                let n = d[1][0].cross(d[0][1]);
                let c = seams[0].n1;
                let sgn = n.dot(c);
                if (a, b) != (0, 8) && n.len() < 1e-12 {
                    return Err(fail("a piece is singular"));
                }
                if (a, b) == (4, 4) {
                    if sign == 0.0 {
                        sign = sgn.signum();
                    } else if sgn.signum() != sign {
                        return Err(fail("the pieces are not oriented alike"));
                    }
                }
            }
        }
    }
    Ok((dev, ang))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The hexagon of a convex corner at the origin with outward face normals `n` (face `i` opposite edge `i`), edge
    /// directions `u`, radii `r` and setback `s` (as `setback_corner_tool` builds it).
    fn hexagon(n: [Vec3; 3], u: [Vec3; 3], r: [f64; 3], s: f64) -> Hexagon {
        let vp = Vec3::ZERO;
        // s <= 0: the smallest setback of the corner tool (the largest ball's), plus 5 % of the largest radius
        let s = if s > 0.0 {
            s
        } else {
            let rm = r[0].max(r[1]).max(r[2]);
            let cm = crate::intersect::solve3(n, [-rm, -rm, -rm]).unwrap();
            (0..3).map(|i| cm.dot(u[i])).fold(0.0f64, f64::max) + 0.05 * rm
        };
        let mut c = [Vec3::ZERO; 3];
        let (mut a_ij, mut a_ik) = ([Vec3::ZERO; 3], [Vec3::ZERO; 3]);
        for i in 0..3 {
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            c[i] = crate::intersect::solve3([n[j], n[k], u[i]], [-r[i], -r[i], s]).unwrap();
            a_ij[i] = c[i] + n[j] * r[i];
            a_ik[i] = c[i] + n[k] * r[i];
        }
        Hexagon { n, u, c, r, a_ij, a_ik, vp, concave: false }
    }

    fn box_corner(r: [f64; 3], s: f64) -> Hexagon {
        let e = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)];
        hexagon(e, [-e[0], -e[1], -e[2]], r, s)
    }

    #[test]
    fn unequal_box_corner_is_g1() {
        for (r, s) in [([3.0, 4.0, 5.0], 5.25), ([2.0, 2.0, 3.0], 3.15), ([2.0, 2.0, 2.0], 3.0), ([1.0, 3.0, 1.5], 4.0)] {
            let p = g1_corner(&box_corner(r, s), 5e-8, 2e-4).unwrap();
            eprintln!("r {r:?} s {s}: boundary {:.2e} normals {:.2e} rad, grid {}", p.boundary_dev, p.g1_angle, p.pieces[0].nu);
            assert!(p.boundary_dev < 5e-7, "{r:?}: boundary {:.3e}", p.boundary_dev);
            assert!(p.g1_angle < 1e-3, "{r:?}: normals {:.3e}", p.g1_angle);
        }
    }

    #[test]
    fn oblique_corner_is_g1() {
        // a drafted box corner: two walls leaning 5 degrees out of the vertical, the top square to the draft axis
        let t = 5f64.to_radians();
        let n0 = Vec3::new(t.cos(), 0.0, t.sin());
        let n1 = Vec3::new(0.0, t.cos(), t.sin());
        let n2 = Vec3::new(0.0, 0.0, 1.0);
        let n = [n0, n1, n2];
        // edge i lies on faces i + 1 and i + 2, away from the vertex into the material
        let mut u = [Vec3::ZERO; 3];
        for i in 0..3 {
            let d = n[(i + 1) % 3].cross(n[(i + 2) % 3]).normalize();
            u[i] = if d.dot(n[i]) < 0.0 { d } else { -d };
        }
        for r in [[2.0, 2.0, 2.0], [2.0, 3.0, 4.0]] {
            let p = g1_corner(&hexagon(n, u, r, 0.0), 5e-8, 2e-4).unwrap();
            eprintln!("oblique r {r:?}: boundary {:.2e} normals {:.2e} rad, grid {}", p.boundary_dev, p.g1_angle, p.pieces[0].nu);
            assert!(p.boundary_dev < 5e-7 && p.g1_angle < 1e-3);
        }
    }
}
