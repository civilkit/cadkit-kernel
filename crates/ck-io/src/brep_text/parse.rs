//! Parser of the OCCT BRep text serialisation ("CASCADE Topology V1/V2/V3"): tables of locations, 2D curves, 3D curves and
//! surfaces, then the shape graph (`TShapes`). Data only: nothing here builds a `Body`.
//!
//! The format is a plain text file. A shape is referenced as `<orientation><index> <location>` where the index counts back
//! from the end of the TShapes list (the last record is `1`) and the location is a 1-based index into the location table
//! (0 = identity). The root reference closes the file.

use crate::step::ImportError;

/// 3x4 affine matrix, row-major (`m[4*i + j]`, translation in column 3).
pub type M = [f64; 12];
pub type P3 = [f64; 3];
pub type P2 = [f64; 2];

pub const IDENT: M = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0];

/// `a * b` (b is applied first).
pub fn mat_mul(a: &M, b: &M) -> M {
    let mut r = [0.0; 12];
    for i in 0..3 {
        for j in 0..3 {
            r[i * 4 + j] = a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j];
        }
        r[i * 4 + 3] = a[i * 4] * b[3] + a[i * 4 + 1] * b[7] + a[i * 4 + 2] * b[11] + a[i * 4 + 3];
    }
    r
}

pub fn mat_det(m: &M) -> f64 {
    m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8])
}

pub fn mat_inv(m: &M) -> Option<M> {
    let d = mat_det(m);
    if !(d.abs() > 1e-300) || !d.is_finite() {
        return None;
    }
    let i = |a: f64| a / d;
    let r = [
        i(m[5] * m[10] - m[6] * m[9]),
        i(m[2] * m[9] - m[1] * m[10]),
        i(m[1] * m[6] - m[2] * m[5]),
        0.0,
        i(m[6] * m[8] - m[4] * m[10]),
        i(m[0] * m[10] - m[2] * m[8]),
        i(m[2] * m[4] - m[0] * m[6]),
        0.0,
        i(m[4] * m[9] - m[5] * m[8]),
        i(m[1] * m[8] - m[0] * m[9]),
        i(m[0] * m[5] - m[1] * m[4]),
        0.0,
    ];
    let mut r = r;
    for k in 0..3 {
        r[k * 4 + 3] = -(r[k * 4] * m[3] + r[k * 4 + 1] * m[7] + r[k * 4 + 2] * m[11]);
    }
    Some(r)
}

pub fn mat_pow(m: &M, p: i64) -> Option<M> {
    let (base, n) = if p < 0 { (mat_inv(m)?, -p) } else { (*m, p) };
    let mut r = IDENT;
    for _ in 0..n.min(64) {
        r = mat_mul(&r, &base);
    }
    Some(r)
}

pub fn apply_pt(m: &M, p: P3) -> P3 {
    [
        m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
        m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
        m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
    ]
}

pub fn apply_dir(m: &M, p: P3) -> P3 {
    [m[0] * p[0] + m[1] * p[1] + m[2] * p[2], m[4] * p[0] + m[5] * p[1] + m[6] * p[2], m[8] * p[0] + m[9] * p[1] + m[10] * p[2]]
}

/// A rotation + translation (no scale, no mirror), to 1e-7.
pub fn is_rigid(m: &M) -> bool {
    let rows = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    for i in 0..3 {
        if (dot(rows[i], rows[i]) - 1.0).abs() > 1e-7 {
            return false;
        }
        for j in i + 1..3 {
            if dot(rows[i], rows[j]).abs() > 1e-7 {
                return false;
            }
        }
    }
    mat_det(m) > 0.0
}

/// Matrices equal to a rounding of 1e-9 (used as a map key).
pub fn loc_key(m: &M) -> [i64; 12] {
    let mut k = [0i64; 12];
    for i in 0..12 {
        k[i] = (m[i] * 1e9).round() as i64;
    }
    k
}

pub fn same_loc(a: &M, b: &M) -> bool {
    (0..12).all(|i| (a[i] - b[i]).abs() <= 1e-9 * (1.0 + a[i].abs()))
}

// ------------------------------------------------------------------------------------------------ geometry records

/// A placement as OCCT stores it: location, main direction, X and Y directions (Y need not be `main x X`).
#[derive(Debug, Clone, Copy)]
pub struct Ax3 {
    pub o: P3,
    pub n: P3,
    pub x: P3,
    pub y: P3,
}

#[derive(Debug, Clone)]
pub enum RCurve {
    Line { o: P3, d: P3 },
    Circle { a: Ax3, r: f64 },
    Ellipse { a: Ax3, major: f64, minor: f64 },
    Parabola { a: Ax3, f: f64 },
    Hyperbola { a: Ax3, major: f64, minor: f64 },
    /// Bezier (rational when `w` is given) or B-spline: knots + multiplicities in OCCT's form, `periodic` meaning the
    /// pole list wraps.
    Spline { deg: usize, periodic: bool, poles: Vec<P3>, w: Option<Vec<f64>>, knots: Vec<f64>, mults: Vec<usize> },
    Unsupported(String),
}

#[derive(Debug, Clone)]
pub enum RCurve2 {
    Line { o: P2, d: P2 },
    Circle { c: P2, x: P2, y: P2, r: f64 },
    Ellipse { c: P2, x: P2, y: P2, major: f64, minor: f64 },
    Parabola { c: P2, x: P2, y: P2, f: f64 },
    Hyperbola { c: P2, x: P2, y: P2, major: f64, minor: f64 },
    Spline { deg: usize, periodic: bool, poles: Vec<P2>, w: Option<Vec<f64>>, knots: Vec<f64>, mults: Vec<usize> },
    Unsupported(String),
}

#[derive(Debug, Clone)]
pub enum RSurface {
    Plane(Ax3),
    Cylinder(Ax3, f64),
    Cone(Ax3, f64, f64),
    Sphere(Ax3, f64),
    Torus(Ax3, f64, f64),
    Extrusion { dir: P3, curve: Box<RCurve> },
    Revolution { o: P3, dir: P3, curve: Box<RCurve> },
    Spline {
        deg_u: usize,
        deg_v: usize,
        per_u: bool,
        per_v: bool,
        nu: usize,
        nv: usize,
        poles: Vec<P3>,
        w: Option<Vec<f64>>,
        ku: Vec<f64>,
        mu: Vec<usize>,
        kv: Vec<f64>,
        mv: Vec<usize>,
    },
    Offset { dist: f64, base: Box<RSurface> },
    Unsupported(String),
}

// ------------------------------------------------------------------------------------------------ shapes

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Vertex,
    Edge,
    Wire,
    Face,
    Shell,
    Solid,
    CompSolid,
    Compound,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Vertex => "vertex",
            Kind::Edge => "edge",
            Kind::Wire => "wire",
            Kind::Face => "face",
            Kind::Shell => "shell",
            Kind::Solid => "solid",
            Kind::CompSolid => "compsolid",
            Kind::Compound => "compound",
        }
    }
}

/// Orientation of a sub-shape in its parent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ori {
    Fwd,
    Rev,
    Internal,
    External,
}

impl Ori {
    /// The orientation of a child as seen from the parent's parent: a reversed parent flips it.
    pub fn compose(self, child: Ori) -> Ori {
        match (self, child) {
            (Ori::Rev, Ori::Fwd) => Ori::Rev,
            (Ori::Rev, Ori::Rev) => Ori::Fwd,
            (Ori::Internal, _) | (Ori::External, _) => self,
            (_, c) => c,
        }
    }
    pub fn flip(self) -> Ori {
        match self {
            Ori::Fwd => Ori::Rev,
            Ori::Rev => Ori::Fwd,
            o => o,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Kid {
    /// Index into `Raw::shapes` (0-based, file order).
    pub idx: usize,
    pub ori: Ori,
    /// Location index (0 = identity).
    pub loc: usize,
}

/// One representation of an edge on a surface.
#[derive(Debug, Clone, Copy)]
pub struct PcRep {
    pub pc1: usize,
    /// Second pcurve of a seam edge (the reverse use), 0 if none.
    pub pc2: usize,
    pub surf: usize,
    pub loc: usize,
    pub first: f64,
    pub last: f64,
}

#[derive(Debug, Clone, Default)]
pub struct REdge {
    pub tol: f64,
    pub degenerated: bool,
    pub same_parameter: bool,
    /// (curve index, location index, first, last)
    pub c3: Option<(usize, usize, f64, f64)>,
    pub pcs: Vec<PcRep>,
}

#[derive(Debug, Clone)]
pub struct RShape {
    pub kind: Kind,
    pub tol: f64,
    /// Vertices: the point.
    pub xyz: P3,
    pub edge: REdge,
    /// Faces: (surface index, location index).
    pub face: (usize, usize),
    pub kids: Vec<Kid>,
}

#[derive(Debug)]
pub struct Raw {
    pub version: u8,
    pub locs: Vec<M>,
    /// 1-based tables (index 0 unused).
    pub curves: Vec<RCurve>,
    pub curves2: Vec<RCurve2>,
    pub surfaces: Vec<RSurface>,
    pub shapes: Vec<RShape>,
    pub root: Option<Kid>,
}

fn err(msg: impl Into<String>) -> ImportError {
    ImportError::new("brepParse", None, msg)
}

/// Token cursor over one section's text.
struct Tok<'a> {
    t: std::str::SplitAsciiWhitespace<'a>,
    what: &'static str,
}

impl<'a> Tok<'a> {
    fn new(s: &'a str, what: &'static str) -> Self {
        Tok { t: s.split_ascii_whitespace(), what }
    }
    fn next(&mut self) -> Result<&'a str, ImportError> {
        self.t.next().ok_or_else(|| err(format!("{}: the text ends inside a record", self.what)))
    }
    fn f(&mut self) -> Result<f64, ImportError> {
        let s = self.next()?;
        let v: f64 = s.parse().map_err(|_| err(format!("{}: '{}' is not a number", self.what, s.chars().take(20).collect::<String>())))?;
        if v.is_finite() {
            Ok(v)
        } else {
            Err(err(format!("{}: a number is not finite", self.what)))
        }
    }
    fn n(&mut self) -> Result<usize, ImportError> {
        let s = self.next()?;
        s.parse::<usize>().map_err(|_| err(format!("{}: '{}' is not a count", self.what, s.chars().take(20).collect::<String>())))
    }
    fn p3(&mut self) -> Result<P3, ImportError> {
        Ok([self.f()?, self.f()?, self.f()?])
    }
    fn p2(&mut self) -> Result<P2, ImportError> {
        Ok([self.f()?, self.f()?])
    }
}

/// Largest number of poles, knots or similar a record may declare (a hostile file must not size an allocation).
const MAX_COUNT: usize = 1 << 22;

fn count(t: &mut Tok) -> Result<usize, ImportError> {
    let n = t.n()?;
    if n > MAX_COUNT {
        return Err(err(format!("{}: a count of {n} is out of range", t.what)));
    }
    Ok(n)
}

fn ax3(t: &mut Tok) -> Result<Ax3, ImportError> {
    Ok(Ax3 { o: t.p3()?, n: t.p3()?, x: t.p3()?, y: t.p3()? })
}

/// Poles (with the weight after each pole when rational) of a curve record.
fn poles3(t: &mut Tok, n: usize, rational: bool) -> Result<(Vec<P3>, Option<Vec<f64>>), ImportError> {
    let mut p = Vec::with_capacity(n.min(4096));
    let mut w = Vec::new();
    for _ in 0..n {
        p.push(t.p3()?);
        if rational {
            w.push(t.f()?);
        }
    }
    Ok((p, rational.then_some(w)))
}

fn poles2(t: &mut Tok, n: usize, rational: bool) -> Result<(Vec<P2>, Option<Vec<f64>>), ImportError> {
    let mut p = Vec::with_capacity(n.min(4096));
    let mut w = Vec::new();
    for _ in 0..n {
        p.push(t.p2()?);
        if rational {
            w.push(t.f()?);
        }
    }
    Ok((p, rational.then_some(w)))
}

fn knots(t: &mut Tok, n: usize) -> Result<(Vec<f64>, Vec<usize>), ImportError> {
    let (mut k, mut m) = (Vec::with_capacity(n.min(4096)), Vec::with_capacity(n.min(4096)));
    for _ in 0..n {
        k.push(t.f()?);
        m.push(t.n()?);
    }
    Ok((k, m))
}

/// A record of the `Curves` table. An unknown type number ends the table (the length of its record is unknown).
fn curve3(t: &mut Tok, depth: u32) -> Result<RCurve, ImportError> {
    if depth > 8 {
        return Err(err("curves: trimmed curves nest too deeply"));
    }
    let ty = t.n()?;
    Ok(match ty {
        1 => RCurve::Line { o: t.p3()?, d: t.p3()? },
        2 => RCurve::Circle { a: ax3(t)?, r: t.f()? },
        3 => RCurve::Ellipse { a: ax3(t)?, major: t.f()?, minor: t.f()? },
        4 => RCurve::Parabola { a: ax3(t)?, f: t.f()? },
        5 => RCurve::Hyperbola { a: ax3(t)?, major: t.f()?, minor: t.f()? },
        6 => {
            let rational = t.n()? != 0;
            let deg = count(t)?;
            let (poles, w) = poles3(t, deg + 1, rational)?;
            RCurve::Spline { deg, periodic: false, poles, w, knots: vec![0.0, 1.0], mults: vec![deg + 1, deg + 1] }
        }
        7 => {
            let rational = t.n()? != 0;
            let periodic = t.n()? != 0;
            let deg = count(t)?;
            let np = count(t)?;
            let nk = count(t)?;
            let (poles, w) = poles3(t, np, rational)?;
            let (knots, mults) = knots(t, nk)?;
            RCurve::Spline { deg, periodic, poles, w, knots, mults }
        }
        8 => {
            t.f()?;
            t.f()?;
            curve3(t, depth + 1)?
        }
        9 => {
            t.f()?;
            t.p3()?;
            curve3(t, depth + 1)?;
            RCurve::Unsupported("offset curve".into())
        }
        k => return Err(err(format!("curves: unknown curve record type {k}"))),
    })
}

fn curve2d(t: &mut Tok, depth: u32) -> Result<RCurve2, ImportError> {
    if depth > 8 {
        return Err(err("curve2ds: trimmed curves nest too deeply"));
    }
    let ty = t.n()?;
    Ok(match ty {
        1 => RCurve2::Line { o: t.p2()?, d: t.p2()? },
        2 => RCurve2::Circle { c: t.p2()?, x: t.p2()?, y: t.p2()?, r: t.f()? },
        3 => RCurve2::Ellipse { c: t.p2()?, x: t.p2()?, y: t.p2()?, major: t.f()?, minor: t.f()? },
        4 => RCurve2::Parabola { c: t.p2()?, x: t.p2()?, y: t.p2()?, f: t.f()? },
        5 => RCurve2::Hyperbola { c: t.p2()?, x: t.p2()?, y: t.p2()?, major: t.f()?, minor: t.f()? },
        6 => {
            let rational = t.n()? != 0;
            let deg = count(t)?;
            let (poles, w) = poles2(t, deg + 1, rational)?;
            RCurve2::Spline { deg, periodic: false, poles, w, knots: vec![0.0, 1.0], mults: vec![deg + 1, deg + 1] }
        }
        7 => {
            let rational = t.n()? != 0;
            let periodic = t.n()? != 0;
            let deg = count(t)?;
            let np = count(t)?;
            let nk = count(t)?;
            let (poles, w) = poles2(t, np, rational)?;
            let (knots, mults) = knots(t, nk)?;
            RCurve2::Spline { deg, periodic, poles, w, knots, mults }
        }
        8 => {
            t.f()?;
            t.f()?;
            curve2d(t, depth + 1)?
        }
        9 => {
            t.f()?;
            curve2d(t, depth + 1)?;
            RCurve2::Unsupported("2D offset curve".into())
        }
        k => return Err(err(format!("curve2ds: unknown curve record type {k}"))),
    })
}

fn surface(t: &mut Tok, depth: u32) -> Result<RSurface, ImportError> {
    if depth > 8 {
        return Err(err("surfaces: trimmed or offset surfaces nest too deeply"));
    }
    let ty = t.n()?;
    Ok(match ty {
        1 => RSurface::Plane(ax3(t)?),
        2 => RSurface::Cylinder(ax3(t)?, t.f()?),
        3 => RSurface::Cone(ax3(t)?, t.f()?, t.f()?),
        4 => RSurface::Sphere(ax3(t)?, t.f()?),
        5 => RSurface::Torus(ax3(t)?, t.f()?, t.f()?),
        6 => {
            let dir = t.p3()?;
            RSurface::Extrusion { dir, curve: Box::new(curve3(t, 0)?) }
        }
        7 => {
            let o = t.p3()?;
            let dir = t.p3()?;
            RSurface::Revolution { o, dir, curve: Box::new(curve3(t, 0)?) }
        }
        10 => {
            for _ in 0..4 {
                t.f()?;
            }
            surface(t, depth + 1)?
        }
        8 => {
            let ur = t.n()? != 0;
            let vr = t.n()? != 0;
            let du = count(t)?;
            let dv = count(t)?;
            let (nu, nv) = (du + 1, dv + 1);
            let (poles, w) = net(t, nu, nv, ur || vr)?;
            RSurface::Spline {
                deg_u: du,
                deg_v: dv,
                per_u: false,
                per_v: false,
                nu,
                nv,
                poles,
                w,
                ku: vec![0.0, 1.0],
                mu: vec![du + 1, du + 1],
                kv: vec![0.0, 1.0],
                mv: vec![dv + 1, dv + 1],
            }
        }
        9 => {
            let ur = t.n()? != 0;
            let vr = t.n()? != 0;
            let per_u = t.n()? != 0;
            let per_v = t.n()? != 0;
            let du = count(t)?;
            let dv = count(t)?;
            let nu = count(t)?;
            let nv = count(t)?;
            let nku = count(t)?;
            let nkv = count(t)?;
            if nu.checked_mul(nv).map_or(true, |x| x > MAX_COUNT) {
                return Err(err("surfaces: a control net is out of range"));
            }
            let (poles, w) = net(t, nu, nv, ur || vr)?;
            let (ku, mu) = knots(t, nku)?;
            let (kv, mv) = knots(t, nkv)?;
            RSurface::Spline { deg_u: du, deg_v: dv, per_u, per_v, nu, nv, poles, w, ku, mu, kv, mv }
        }
        11 => {
            let dist = t.f()?;
            RSurface::Offset { dist, base: Box::new(surface(t, depth + 1)?) }
        }
        k => return Err(err(format!("surfaces: unknown surface record type {k}"))),
    })
}

/// `nu * nv` poles, u outer and v inner, each followed by its weight when rational.
fn net(t: &mut Tok, nu: usize, nv: usize, rational: bool) -> Result<(Vec<P3>, Option<Vec<f64>>), ImportError> {
    if nu.checked_mul(nv).map_or(true, |x| x > MAX_COUNT) {
        return Err(err("surfaces: a control net is out of range"));
    }
    poles3(t, nu * nv, rational)
}

// ------------------------------------------------------------------------------------------------ sections

const SECTIONS: [&str; 8] = ["Locations", "Curve2ds", "Curves", "Polygon3D", "PolygonOnTriangulations", "Surfaces", "Triangulations", "TShapes"];

/// Text of each section (the part after its header line) and the count on the header line.
fn split_sections(text: &str) -> Result<Vec<Option<(usize, &str)>>, ImportError> {
    let mut found: Vec<(usize, usize, usize, usize)> = vec![]; // (section, header start, body start, count)
    let mut pos = 0;
    let mut next_sec = 0;
    for line in text.split_inclusive('\n') {
        let start = pos;
        pos += line.len();
        if next_sec >= SECTIONS.len() {
            break;
        }
        let l = line.trim_end();
        // sections come in a fixed order; a header is the section name followed by its count
        for (si, name) in SECTIONS.iter().enumerate().skip(next_sec) {
            if let Some(rest) = l.strip_prefix(name) {
                if let Some(c) = rest.strip_prefix(' ') {
                    if let Ok(n) = c.trim().parse::<usize>() {
                        found.push((si, start, pos, n));
                        next_sec = si + 1;
                        break;
                    }
                }
            }
        }
    }
    let mut out: Vec<Option<(usize, &str)>> = vec![None; SECTIONS.len()];
    for (k, &(si, _hs, bs, n)) in found.iter().enumerate() {
        let end = found.get(k + 1).map_or(text.len(), |f| f.1);
        out[si] = Some((n, &text[bs..end.max(bs)]));
    }
    Ok(out)
}

fn parse_locations(n: usize, body: &str) -> Result<Vec<M>, ImportError> {
    let mut t = Tok::new(body, "locations");
    let mut locs: Vec<M> = Vec::with_capacity(n.min(4096) + 1);
    locs.push(IDENT);
    for _ in 0..n {
        let kind = t.n()?;
        if kind == 1 {
            let mut m = [0.0; 12];
            for v in m.iter_mut() {
                *v = t.f()?;
            }
            locs.push(m);
        } else if kind == 2 {
            // L = a1^p1 * a2^p2 * ... listed innermost first, so the product runs the other way
            let mut items: Vec<M> = vec![];
            loop {
                let i = t.n()?;
                if i == 0 {
                    break;
                }
                let p: i64 = t.next()?.parse().map_err(|_| err("locations: bad power"))?;
                let base = locs.get(i).ok_or_else(|| err("locations: a location refers to one not yet defined"))?;
                items.push(mat_pow(base, p).ok_or_else(|| err("locations: a location is not invertible"))?);
                if items.len() > 4096 {
                    return Err(err("locations: a composite location is too long"));
                }
            }
            let mut m = IDENT;
            for it in items.iter().rev() {
                m = mat_mul(&m, it);
            }
            locs.push(m);
        } else {
            return Err(err(format!("locations: unknown location kind {kind}")));
        }
    }
    Ok(locs)
}

fn is_flags(l: &str) -> bool {
    let l = l.trim();
    l.len() == 7 && l.bytes().all(|b| b == b'0' || b == b'1')
}

fn parse_ori(c: char) -> Option<Ori> {
    Some(match c {
        '+' => Ori::Fwd,
        '-' => Ori::Rev,
        'i' => Ori::Internal,
        'e' => Ori::External,
        _ => return None,
    })
}

fn kind_of(s: &str) -> Option<Kind> {
    Some(match s {
        "Ve" => Kind::Vertex,
        "Ed" => Kind::Edge,
        "Wi" => Kind::Wire,
        "Fa" => Kind::Face,
        "Sh" => Kind::Shell,
        "So" => Kind::Solid,
        "CS" => Kind::CompSolid,
        "Co" => Kind::Compound,
        _ => return None,
    })
}

fn parse_edge(lines: &[&str]) -> Result<REdge, ImportError> {
    let mut e = REdge::default();
    let mut it = lines.iter().filter(|l| !l.trim().is_empty());
    let head: Vec<&str> = it.next().ok_or_else(|| err("shapes: an edge record is empty"))?.split_ascii_whitespace().collect();
    e.tol = head.first().and_then(|s| s.parse().ok()).unwrap_or(0.0);
    e.same_parameter = head.get(1).map_or(true, |s| *s != "0");
    e.degenerated = head.get(3).map_or(false, |s| *s != "0");
    for l in it {
        let t: Vec<&str> = l.split_ascii_whitespace().collect();
        let num = |i: usize| -> Option<f64> { t.get(i).and_then(|s| s.parse().ok()) };
        let idx = |i: usize| -> Option<usize> { t.get(i).and_then(|s| s.parse().ok()) };
        match t.first().copied() {
            Some("0") | None => break,
            Some("1") => {
                if let (Some(c), Some(loc), Some(a), Some(b)) = (idx(1), idx(2), num(3), num(4)) {
                    if e.c3.is_none() {
                        e.c3 = Some((c, loc, a, b));
                    }
                }
            }
            Some("2") => {
                if let (Some(pc), Some(s), Some(loc), Some(a), Some(b)) = (idx(1), idx(2), idx(3), num(4), num(5)) {
                    e.pcs.push(PcRep { pc1: pc, pc2: 0, surf: s, loc, first: a, last: b });
                }
            }
            Some("3") => {
                // `3 pc1 pc2<continuity> surf loc first last`; the continuity name is glued to pc2 or follows it
                let Some(pc1) = idx(1) else { continue };
                let Some(second) = t.get(2) else { continue };
                let digits: String = second.chars().take_while(|c| c.is_ascii_digit()).collect();
                let Ok(pc2) = digits.parse::<usize>() else { continue };
                let mut k = 3;
                if digits.len() == second.len() && t.get(3).map_or(false, |s| s.chars().next().map_or(false, |c| c.is_ascii_alphabetic())) {
                    k = 4;
                }
                if let (Some(s), Some(loc), Some(a), Some(b)) = (idx(k), idx(k + 1), num(k + 2), num(k + 3)) {
                    e.pcs.push(PcRep { pc1, pc2, surf: s, loc, first: a, last: b });
                }
            }
            // regularity, 3D polygon, polygons on triangulations or surfaces: nothing the body needs
            Some(_) => {}
        }
    }
    Ok(e)
}

/// Parse a BRep text file.
pub fn parse(text: &str) -> Result<Raw, ImportError> {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    // header: `DBRep_DrawableShape` (optional), then `CASCADE Topology V<n>`
    let head_end = text.char_indices().nth(2000).map_or(text.len(), |x| x.0);
    let Some(hp) = text[..head_end].find("CASCADE Topology V") else {
        return Err(err("the text is not an OCCT BRep file (no 'CASCADE Topology' header)"));
    };
    let version = text[hp + 18..].chars().next().and_then(|c| c.to_digit(10)).unwrap_or(1) as u8;
    let secs = split_sections(text)?;
    let Some((nloc, locbody)) = secs[0] else { return Err(err("the BRep text has no Locations section")) };
    let locs = parse_locations(nloc, locbody)?;
    let mut curves2 = vec![RCurve2::Unsupported("index 0".into())];
    if let Some((n, body)) = secs[1] {
        let mut t = Tok::new(body, "curve2ds");
        for _ in 0..n {
            match curve2d(&mut t, 0) {
                Ok(c) => curves2.push(c),
                Err(e) => {
                    // the length of an unknown record is unknown: everything after it is unusable
                    let why = e.message.clone();
                    while curves2.len() <= n {
                        curves2.push(RCurve2::Unsupported(why.clone()));
                    }
                    break;
                }
            }
        }
    }
    let mut curves = vec![RCurve::Unsupported("index 0".into())];
    if let Some((n, body)) = secs[2] {
        let mut t = Tok::new(body, "curves");
        for _ in 0..n {
            match curve3(&mut t, 0) {
                Ok(c) => curves.push(c),
                Err(e) => {
                    let why = e.message.clone();
                    while curves.len() <= n {
                        curves.push(RCurve::Unsupported(why.clone()));
                    }
                    break;
                }
            }
        }
    }
    let mut surfaces = vec![RSurface::Unsupported("index 0".into())];
    if let Some((n, body)) = secs[5] {
        let mut t = Tok::new(body, "surfaces");
        for _ in 0..n {
            match surface(&mut t, 0) {
                Ok(s) => surfaces.push(s),
                Err(e) => {
                    let why = e.message.clone();
                    while surfaces.len() <= n {
                        surfaces.push(RSurface::Unsupported(why.clone()));
                    }
                    break;
                }
            }
        }
    }
    let Some((nshapes, body)) = secs[7] else { return Err(err("the BRep text has no TShapes section")) };
    let lines: Vec<&str> = body.lines().collect();
    let mut pos = 0;
    let mut shapes: Vec<RShape> = Vec::with_capacity(nshapes.min(1 << 16));
    while shapes.len() < nshapes {
        while pos < lines.len() && lines[pos].trim().is_empty() {
            pos += 1;
        }
        let Some(l) = lines.get(pos) else { return Err(err("shapes: the text ends before the shape list is complete")) };
        let name = l.trim();
        let kind = kind_of(name).ok_or_else(|| err(format!("shapes: unknown shape record '{}'", name.chars().take(12).collect::<String>())))?;
        pos += 1;
        let start = pos;
        while pos < lines.len() && !is_flags(lines[pos]) {
            pos += 1;
        }
        if pos >= lines.len() {
            return Err(err("shapes: a shape record has no flags line"));
        }
        let geo = &lines[start..pos];
        pos += 1;
        let mut kids_txt = String::new();
        loop {
            let Some(l) = lines.get(pos) else { return Err(err("shapes: a shape's child list is not closed with '*'")) };
            pos += 1;
            kids_txt.push(' ');
            kids_txt.push_str(l);
            if l.contains('*') {
                break;
            }
        }
        let mut sh = RShape { kind, tol: 0.0, xyz: [0.0; 3], edge: REdge::default(), face: (0, 0), kids: vec![] };
        match kind {
            Kind::Vertex => {
                let mut it = geo.iter().filter(|l| !l.trim().is_empty());
                sh.tol = it.next().and_then(|l| l.trim().split_ascii_whitespace().next()).and_then(|s| s.parse().ok()).unwrap_or(0.0);
                let xyz: Vec<f64> = it.next().map(|l| l.split_ascii_whitespace().filter_map(|s| s.parse().ok()).collect()).unwrap_or_default();
                if xyz.len() < 3 || xyz.iter().any(|v| !v.is_finite()) {
                    return Err(err("shapes: a vertex has no point"));
                }
                sh.xyz = [xyz[0], xyz[1], xyz[2]];
            }
            Kind::Edge => {
                sh.edge = parse_edge(geo)?;
                sh.tol = sh.edge.tol;
            }
            Kind::Face => {
                let l = geo.iter().find(|l| !l.trim().is_empty()).ok_or_else(|| err("shapes: a face record is empty"))?;
                let t: Vec<&str> = l.split_ascii_whitespace().collect();
                let g = |i: usize| t.get(i).and_then(|s| s.parse::<usize>().ok()).unwrap_or(0);
                sh.tol = t.get(1).and_then(|s| s.parse().ok()).unwrap_or(0.0);
                sh.face = (g(2), g(3));
            }
            _ => {}
        }
        let toks: Vec<&str> = kids_txt.split_ascii_whitespace().collect();
        let mut i = 0;
        while i < toks.len() && toks[i] != "*" {
            let t = toks[i];
            let mut ch = t.chars();
            let o = ch.next().and_then(parse_ori).ok_or_else(|| err(format!("shapes: bad child reference '{}'", t.chars().take(12).collect::<String>())))?;
            let back: usize = ch.as_str().parse().map_err(|_| err("shapes: bad child index"))?;
            let loc: usize = toks.get(i + 1).and_then(|s| s.parse().ok()).ok_or_else(|| err("shapes: a child reference has no location"))?;
            if back == 0 || back > nshapes {
                return Err(err("shapes: a child index is out of range"));
            }
            if loc >= locs.len() {
                return Err(err("shapes: a child location is out of range"));
            }
            sh.kids.push(Kid { idx: nshapes - back, ori: o, loc });
            i += 2;
        }
        shapes.push(sh);
    }
    // children must come before their parents (index below the parent's): a cycle would loop a walk forever
    for (i, s) in shapes.iter().enumerate() {
        if s.kids.iter().any(|k| k.idx >= i) {
            return Err(err("shapes: a shape refers to one that follows it (not a valid shape list)"));
        }
    }
    // the root reference: the first token pair after the list
    let mut root = None;
    let rest: Vec<&str> = lines[pos..].iter().flat_map(|l| l.split_ascii_whitespace()).collect();
    if let Some(t) = rest.first() {
        let mut ch = t.chars();
        if let (Some(o), Ok(back), Some(loc)) = (ch.next().and_then(parse_ori), ch.as_str().parse::<usize>(), rest.get(1).and_then(|s| s.parse::<usize>().ok())) {
            if back >= 1 && back <= nshapes && loc < locs.len() {
                root = Some(Kid { idx: nshapes - back, ori: o, loc });
            }
        }
    }
    for e in shapes.iter().filter(|s| s.kind == Kind::Edge) {
        if let Some((c, l, _, _)) = e.edge.c3 {
            if c >= curves.len() || l >= locs.len() {
                return Err(err("shapes: an edge refers to a curve or location that is not in the file"));
            }
        }
        for p in &e.edge.pcs {
            if p.pc1 >= curves2.len() || p.pc2 >= curves2.len() || p.surf >= surfaces.len() || p.loc >= locs.len() {
                return Err(err("shapes: an edge refers to a 2D curve, surface or location that is not in the file"));
            }
        }
    }
    for f in shapes.iter().filter(|s| s.kind == Kind::Face) {
        if f.face.0 >= surfaces.len() || f.face.1 >= locs.len() {
            return Err(err("shapes: a face refers to a surface or location that is not in the file"));
        }
    }
    Ok(Raw { version, locs, curves, curves2, surfaces, shapes, root })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_text_that_is_not_brep() {
        assert_eq!(parse("ISO-10303-21;").unwrap_err().code, "brepParse");
        assert!(parse("").is_err());
    }

    #[test]
    fn composite_location_runs_innermost_first() {
        // a = translate x 1, b = translate y 2 (they commute) and c = rotate 90 about z: [a, c] = c * a
        let text = "CASCADE Topology V1\nLocations 3\n1\n1 0 0 1\n0 1 0 0\n0 0 1 0\n1\n0 -1 0 0\n1 0 0 0\n0 0 1 0\n2 1 1 2 1 0\nCurve2ds 0\nCurves 0\nPolygon3D 0\nPolygonOnTriangulations 0\nSurfaces 0\nTriangulations 0\n\nTShapes 0\n\n";
        let r = parse(text).unwrap();
        // (1,0,0) -> a: (2,0,0) -> then c: (0,2,0)
        let p = apply_pt(&r.locs[3], [1.0, 0.0, 0.0]);
        assert!((p[0]).abs() < 1e-12 && (p[1] - 2.0).abs() < 1e-12, "{p:?}");
    }
}
