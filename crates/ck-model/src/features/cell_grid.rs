//! `cellGrid`: a regular grid of cells (vents, grilles, perforations) cut through a face as ONE feature, on a flat face or round a
//! cylindrical wall (docs/kernel-interface.md, "cellGrid").
//!
//! ```json
//! {"type":"cellGrid","id":"F4","face":"F1.C1","shape":"hex","size":6,"web":1.5,"margin":3,
//!  "area":{"width":60,"height":40,"offset":[0,0]},"angle":0,"depth":"through"}
//! ```
//!
//! * `face`: one planar or cylindrical face (a name, or `{face}`); cells are cut into the material under it, along the face normal.
//! * `shape`: `rect` (`size` = `[width, height]`, one number = square), `circle` (`size` = diameter), `hex` (`size` = across flats;
//!   two flats are parallel to the grid's x axis, so a row of hexagons points along it) or `slot` (`size` = `[length, width]`,
//!   the long side along x, round ends).
//! * Spacing: `web` = the wall left between neighbouring cells (default half the smaller cell size) or `pitch` = `[px, py]` (one
//!   number = both) between cell centres; `pitch` wins. `stagger` (default true for `hex`, false otherwise) shifts every second
//!   column by half a row pitch: for a hexagon with `web` the pitch is the honeycomb one (`py = size + web`, `px = 0.866 py`).
//! * Area. `rows` + `columns` (both): exactly that many, centred on the area. Otherwise the grid fills the area. The area is, in
//!   order: the closed regions of `sketch` (+ `profiles`, as for `wrap`), on a flat face in the plane of the face; or the rectangle
//!   `area` `{width, height, offset: [dx, dy]}` centred on the middle of the face (its bounding box) moved by `offset`; or the
//!   whole face. Cells keep `margin` (default `web`) clear of the area's boundary, and a cell is cut only when it fits whole,
//!   unless `keepPartial: true` (flat faces only; round a cylinder it is refused): then the face's own outline and holes do not
//!   keep a margin, a cell that crosses an edge is cut and trimmed to the face (the boolean does the trimming), a cell that lies
//!   wholly inside but would leave a wall thinner than `web` to an edge, or whose part on the face is smaller than
//!   `max(web^2, 0.25 mm^2)`, is left out as a sliver. An explicit `area` / `sketch` still holds whole cells (with `margin`); only
//!   the face edge trims. The marker adds `partialCells` and `droppedSlivers`. Several ways of laying the lattice (even and odd counts) are tried and the one
//!   that fits most cells wins.
//! * `angle` (degrees): turns the grid and the cells about the area's centre.
//! * `depth`: a number (blind, mm) or `"through"` / absent (through the wall; round a cylinder the wall thickness is measured at
//!   the cells and the tool stops a little beyond it).
//! * Cylinder: area `width` is arc length (mm) at the face radius, `height` the length along the axis; `offset` is `[arc, axial]`
//!   from `[0, middle of the face]`. With `width` absent the area is the full turn: a RING; the column count is the largest whole
//!   number of columns that fit (even for a staggered grid, so the pattern closes), the pitch is widened to `circumference /
//!   columns`, and the seam of the face runs between two columns. A ring can only be turned by a multiple of 180 degrees (the lattice and the cells are point-symmetric, so it comes out the same); any other `angle` is refused.
//! * Names: the walls of a cell are `<id>.S.c<j>r<i>e<k>` (column `j`, row `i` counted from the middle of the grid, `m` before a
//!   negative number: `cm2r1e0`; `e<k>` the k-th edge of the outline), so they do not move when cells are added at the edge.
//!   The floor of a blind flat cell is `<id>.C1~<n>` (n in row-major order, as the tool numbers its lumps). Marker
//!   `markers[] = [id, {cells, columns, rows, pitch, shape, surface}]`.
//! * Errors: `nothingToCut`, `missingReference` (face), `invalidValue {field, detail}`, `cellGridFaceUnsupported {faceKind}`,
//!   `cellGridCellsOverlap {gap, pitch, size}`, `cellGridWebTooThin {gap, min}`, `cellGridEmpty`, `cellGridOutsideFace {cells}`,
//!   `cellGridTooMany {count, max}`, `cellGridSolid`, `cellGridFailed {detail}` and the boolean errors; the body is left as it
//!   was.

use super::extrude::{self, Combine, Tool};
use super::wrap::{self, WrapOpts};
use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::{Frame, Vec3};
use ck_geom::surface::Surface;
use ck_geom::Vec2;
use ck_json::Json;
use ck_ops::boolean::classify::{point_in_face_cached, Class, LoopCache, Solid, Where};
use ck_topo::body::{Body, FaceId};
use ck_topo::make::{ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{PI, TAU};

pub const CELL_GRID_FACE_UNSUPPORTED: &str = "cellGridFaceUnsupported";
pub const CELL_GRID_CELLS_OVERLAP: &str = "cellGridCellsOverlap";
pub const CELL_GRID_WEB_TOO_THIN: &str = "cellGridWebTooThin";
pub const CELL_GRID_EMPTY: &str = "cellGridEmpty";
pub const CELL_GRID_OUTSIDE_FACE: &str = "cellGridOutsideFace";
pub const CELL_GRID_TOO_MANY: &str = "cellGridTooMany";
pub const CELL_GRID_SOLID: &str = "cellGridSolid";
pub const CELL_GRID_FAILED: &str = "cellGridFailed";

/// Most cells one feature cuts (one boolean with that many tool lumps).
pub const MAX_CELLS: usize = 1000;
/// Thinnest wall between two cells (mm).
pub const MIN_WEB: f64 = 0.02;

type P2 = [f64; 2];

fn s(x: &str) -> Json {
    Json::Str(x.into())
}
fn n(x: f64) -> Json {
    Json::Num(x)
}
fn bad(field: &str, detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("field", s(field)).with("detail", s(detail))
}
fn failed(detail: &str) -> FeatureError {
    FeatureError::new(CELL_GRID_FAILED).with("detail", s(detail))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    Rect { w: f64, h: f64 },
    Circle { d: f64 },
    Hex { f: f64 },
    Slot { l: f64, w: f64 },
}

impl Shape {
    fn name(&self) -> &'static str {
        match self {
            Shape::Rect { .. } => "rect",
            Shape::Circle { .. } => "circle",
            Shape::Hex { .. } => "hex",
            Shape::Slot { .. } => "slot",
        }
    }
    /// Full width and height of the cell's box in the grid frame (before `angle`).
    fn bbox(&self) -> (f64, f64) {
        match *self {
            Shape::Rect { w, h } => (w, h),
            Shape::Circle { d } => (d, d),
            Shape::Hex { f } => (2.0 * f / 3f64.sqrt(), f),
            Shape::Slot { l, w } => (l, w),
        }
    }
    /// Radius of the circle about the cell centre that holds the cell.
    fn reach(&self) -> f64 {
        let (w, h) = self.bbox();
        0.5 * w.hypot(h)
    }
}

#[derive(Debug, Clone)]
enum AreaSpec {
    Face,
    Rect { width: Option<f64>, height: Option<f64>, offset: P2 },
    Sketch { id: String },
}

#[derive(Debug, Clone)]
struct Spec {
    shape: Shape,
    pitch: P2,
    stagger: bool,
    margin: f64,
    angle: f64,
    counts: Option<(usize, usize)>,
    depth: Option<f64>,
    area: AreaSpec,
    keep_partial: bool,
    /// The wall the grid leaves between cells (the thinnest wall kept next to an edge when cells are cut partly).
    web: f64,
}

fn pair(state: &RegenState, f: &Feature, key: &str) -> Result<Option<Vec<f64>>, FeatureError> {
    let ev = |v: &Json| crate::expr::eval_field(Some(v), &state.vars, 0.0).map_err(FeatureError::new);
    match f.raw.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(Json::Arr(a)) => {
            let mut out = vec![];
            for v in a {
                let x = ev(v)?;
                if !x.is_finite() {
                    return Err(bad(key, "must be finite numbers"));
                }
                out.push(x);
            }
            Ok(Some(out))
        }
        Some(v) => {
            let x = ev(v)?;
            if !x.is_finite() {
                return Err(bad(key, "must be a finite number"));
            }
            Ok(Some(vec![x]))
        }
    }
}

fn count(state: &RegenState, f: &Feature, key: &str) -> Result<Option<usize>, FeatureError> {
    if matches!(f.raw.get(key), None | Some(Json::Null)) {
        return Ok(None);
    }
    let v = state.num(f, key, 0.0)?;
    if !(v.is_finite() && v >= 1.0 && v == v.round() && v <= 100_000.0) {
        return Err(bad(key, "must be a whole number of at least 1"));
    }
    Ok(Some(v as usize))
}

fn parse(state: &RegenState, f: &Feature) -> Result<Spec, FeatureError> {
    let size = pair(state, f, "size")?.ok_or_else(|| bad("size", "give the cell size"))?;
    for v in &size {
        if !(*v > 0.0) {
            return Err(bad("size", "must be positive"));
        }
    }
    let shape = match f.raw.get_str("shape").unwrap_or("rect") {
        "rect" | "square" => match size.as_slice() {
            [a] => Shape::Rect { w: *a, h: *a },
            [a, b] => Shape::Rect { w: *a, h: *b },
            _ => return Err(bad("size", "one number, or [width, height]")),
        },
        "circle" => match size.as_slice() {
            [d] => Shape::Circle { d: *d },
            [a, b] if (a - b).abs() <= 1e-9 * a.max(*b) => Shape::Circle { d: *a },
            _ => return Err(bad("size", "a circle takes one diameter (use slot for an elongated round cell)")),
        },
        "hex" | "hexagon" => match size.as_slice() {
            [a] => Shape::Hex { f: *a },
            _ => return Err(bad("size", "a hexagon takes one number, the distance across flats")),
        },
        "slot" => match size.as_slice() {
            [l, w] if l > w => Shape::Slot { l: *l, w: *w },
            [l, w] if l == w => Shape::Circle { d: *l },
            _ => return Err(bad("size", "a slot takes [length, width] with the length the larger")),
        },
        _ => return Err(bad("shape", "rect, circle, hex or slot")),
    };
    let stagger = match f.raw.get("stagger") {
        None | Some(Json::Null) => matches!(shape, Shape::Hex { .. }),
        Some(Json::Bool(b)) => *b,
        Some(_) => return Err(bad("stagger", "true or false")),
    };
    let keep_partial = match f.raw.get("keepPartial") {
        None | Some(Json::Null) => false,
        Some(Json::Bool(b)) => *b,
        Some(_) => return Err(bad("keepPartial", "true or false")),
    };
    let (bw, bh) = shape.bbox();
    let web = match pair(state, f, "web")? {
        Some(v) if v.len() == 1 && v[0] >= 0.0 => Some(v[0]),
        Some(_) => return Err(bad("web", "a number of 0 or more")),
        None => None,
    };
    let pitch = match pair(state, f, "pitch")? {
        Some(v) => match v.as_slice() {
            [p] => [*p, *p],
            [a, b] => [*a, *b],
            _ => return Err(bad("pitch", "one number, or [x, y]")),
        },
        None => {
            let w = web.unwrap_or(0.5 * bw.min(bh));
            match shape {
                Shape::Hex { f: fl } if stagger => [(fl + w) * 3f64.sqrt() / 2.0, fl + w],
                _ => [bw + w, bh + w],
            }
        }
    };
    if !(pitch[0] > 0.0 && pitch[1] > 0.0) {
        return Err(bad("pitch", "must be positive"));
    }
    let web_for_margin = web.unwrap_or_else(|| (pitch[0] - bw).min(pitch[1] - bh).max(0.0));
    let margin = match pair(state, f, "margin")? {
        Some(v) if v.len() == 1 && v[0] >= 0.0 => v[0],
        Some(_) => return Err(bad("margin", "a number of 0 or more")),
        None => web_for_margin,
    };
    let angle = state.num(f, "angle", 0.0)?;
    if !angle.is_finite() {
        return Err(bad("angle", "must be a finite number"));
    }
    let counts = match (count(state, f, "rows")?, count(state, f, "columns")?) {
        (Some(r), Some(c)) => Some((r, c)),
        (None, None) => None,
        _ => return Err(bad("rows", "give both rows and columns, or neither to fill the area")),
    };
    let depth = match f.raw.get("depth") {
        None | Some(Json::Null) => None,
        Some(Json::Str(t)) if t == "through" => None,
        Some(_) => {
            let d = state.size(f, "depth", 0.0)?;
            if !(d > 0.0) {
                return Err(bad("depth", "a number above 0, or \"through\""));
            }
            Some(d)
        }
    };
    let area = if let Some(Json::Str(id)) = f.raw.get("sketch") {
        AreaSpec::Sketch { id: id.clone() }
    } else if let Some(a @ Json::Obj(_)) = f.raw.get("area") {
        let g = |k: &str| -> Result<Option<f64>, FeatureError> {
            match a.get(k) {
                None | Some(Json::Null) => Ok(None),
                Some(v) => {
                    let x = crate::expr::eval_field(Some(v), &state.vars, 0.0).map_err(FeatureError::new)?;
                    if !(x.is_finite() && x > 0.0) {
                        return Err(bad("area", &format!("{k} must be a number above 0")));
                    }
                    Ok(Some(x))
                }
            }
        };
        let mut offset = [0.0, 0.0];
        if let Some(Json::Arr(o)) = a.get("offset") {
            if o.len() != 2 {
                return Err(bad("area", "offset is [dx, dy]"));
            }
            for k in 0..2 {
                offset[k] = crate::expr::eval_field(Some(&o[k]), &state.vars, 0.0).map_err(FeatureError::new)?;
                if !offset[k].is_finite() {
                    return Err(bad("area", "offset must be finite numbers"));
                }
            }
        }
        AreaSpec::Rect { width: g("width")?, height: g("height")?, offset }
    } else {
        AreaSpec::Face
    };
    Ok(Spec { shape, pitch, stagger, margin, angle: angle.to_radians(), counts, depth, area, keep_partial, web: web_for_margin })
}

// ------------------------------------------------------------------------------------------------------ 2D helpers

fn rot(p: P2, a: f64) -> P2 {
    let (c, s_) = (a.cos(), a.sin());
    [p[0] * c - p[1] * s_, p[0] * s_ + p[1] * c]
}

fn seg_dist(p: P2, a: P2, b: P2) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
}

fn segs_cross(a: P2, b: P2, c: P2, d: P2) -> bool {
    let o = |p: P2, q: P2, r: P2| (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    let (d1, d2, d3, d4) = (o(c, d, a), o(c, d, b), o(a, b, c), o(a, b, d));
    ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
}

fn in_poly(p: P2, poly: &[P2]) -> bool {
    let mut inside = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0] {
            inside = !inside;
        }
    }
    inside
}

/// Smallest distance between two closed polygons (0 when they cross or one holds the other).
fn poly_gap(p: &[P2], q: &[P2]) -> f64 {
    if in_poly(p[0], q) || in_poly(q[0], p) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for i in 0..p.len() {
        let (a, b) = (p[i], p[(i + 1) % p.len()]);
        for j in 0..q.len() {
            let (c, d) = (q[j], q[(j + 1) % q.len()]);
            if segs_cross(a, b, c, d) {
                return 0.0;
            }
            best = best.min(seg_dist(a, c, d)).min(seg_dist(b, c, d)).min(seg_dist(c, a, b)).min(seg_dist(d, a, b));
        }
    }
    best
}

fn v2(p: P2) -> Vec2 {
    Vec2::new(p[0], p[1])
}

fn tag_num(k: i64) -> String {
    if k < 0 {
        format!("m{}", -k)
    } else {
        k.to_string()
    }
}

/// The outline of one cell as exact profile segments, centred on `c`, turned by `ang`.
fn cell_loop(shape: &Shape, c: P2, ang: f64, prefix: &str) -> ProfileLoop {
    let at = |p: P2| -> P2 {
        let r = rot(p, ang);
        [c[0] + r[0], c[1] + r[1]]
    };
    let tag = |k: usize| format!("{prefix}e{k}");
    let mut segs = vec![];
    match *shape {
        Shape::Rect { w, h } => {
            let pts = [[-w / 2.0, -h / 2.0], [w / 2.0, -h / 2.0], [w / 2.0, h / 2.0], [-w / 2.0, h / 2.0]];
            for k in 0..4 {
                segs.push(ProfileSeg::line(&tag(k), v2(at(pts[k])), v2(at(pts[(k + 1) % 4]))));
            }
        }
        Shape::Circle { d } => segs.push(ProfileSeg::circle(&tag(0), v2(c), d / 2.0)),
        Shape::Hex { f } => {
            let r = f / 3f64.sqrt();
            let pts: Vec<P2> = (0..6).map(|k| [r * (k as f64 * PI / 3.0).cos(), r * (k as f64 * PI / 3.0).sin()]).collect();
            for k in 0..6 {
                segs.push(ProfileSeg::line(&tag(k), v2(at(pts[k])), v2(at(pts[(k + 1) % 6]))));
            }
        }
        Shape::Slot { l, w } => {
            let (hl, rr) = ((l - w) / 2.0, w / 2.0);
            segs.push(ProfileSeg::line(&tag(0), v2(at([-hl, -rr])), v2(at([hl, -rr]))));
            segs.push(ProfileSeg::arc(&tag(1), v2(at([hl, 0.0])), v2(at([hl, -rr])), v2(at([hl, rr]))));
            segs.push(ProfileSeg::line(&tag(2), v2(at([hl, rr])), v2(at([-hl, rr]))));
            segs.push(ProfileSeg::arc(&tag(3), v2(at([-hl, 0.0])), v2(at([-hl, rr])), v2(at([-hl, -rr]))));
        }
    }
    ProfileLoop::new(segs)
}

fn loop_points(l: &ProfileLoop) -> Vec<P2> {
    let mut out = vec![];
    for sg in &l.segs {
        let k = match sg.curve {
            ck_geom::curve2::Curve2::Line { .. } => 4,
            _ => ((sg.t1 - sg.t0).abs() / TAU * 96.0).ceil().max(12.0) as usize,
        };
        for i in 0..k {
            let t = sg.t_start() + (sg.t_end() - sg.t_start()) * i as f64 / k as f64;
            let p = sg.curve.eval(t);
            out.push([p.x, p.y]);
        }
    }
    out
}

/// The cell at the origin in the grid frame, as dense points (for the gap and fit tests).
fn local_points(shape: &Shape) -> Vec<P2> {
    loop_points(&cell_loop(shape, [0.0, 0.0], 0.0, "t"))
}

// ------------------------------------------------------------------------------------------------------ lattice

#[derive(Debug, Clone, Copy)]
struct Grid {
    pitch: P2,
    stagger: bool,
    ang: f64,
    c: P2,
}

impl Grid {
    /// Centre of the cell in column `j`, row `i` (in the face's 2D frame). `cp`, `rp`: 0 or 0.5, the lattice offsets.
    fn at(&self, j: i64, i: i64, cp: f64, rp: f64) -> P2 {
        let x = (j as f64 + cp) * self.pitch[0];
        let mut y = (i as f64 + rp) * self.pitch[1];
        if self.stagger {
            y += if j.rem_euclid(2) == 1 { 0.25 } else { -0.25 } * self.pitch[1];
        }
        let r = rot([x, y], self.ang);
        [self.c[0] + r[0], self.c[1] + r[1]]
    }
}

#[derive(Debug, Clone)]
struct CellAt {
    j: i64,
    i: i64,
    c: P2,
    /// Cut to the edge of the face (it crosses the outline or a hole).
    partial: bool,
}

/// Does a whole cell fit? `pts` are its outline points in the face's 2D frame.
trait Fit {
    fn verdict(&mut self, pts: &[P2]) -> V;
    fn fits(&mut self, pts: &[P2]) -> bool {
        matches!(self.verdict(pts), V::Whole | V::Partial)
    }
}

/// What a candidate cell does against the face: cut whole, cut trimmed to the face, left out as too small a piece (a sliver: it would
/// leave a wall thinner than the web, or only a speck of cell inside the face), or entirely outside.
#[derive(Debug, Clone, Copy, PartialEq)]
enum V {
    Whole,
    Partial,
    Sliver,
    Out,
}

struct PolyArea {
    outer: Vec<Vec<P2>>,
    holes: Vec<Vec<P2>>,
    margin: f64,
}

impl PolyArea {
    fn fits_pt(&self, p: P2) -> bool {
        if !self.outer.iter().any(|o| in_poly(p, o)) || self.holes.iter().any(|h| in_poly(p, h)) {
            return false;
        }
        if self.margin <= 0.0 {
            return true;
        }
        for l in self.outer.iter().chain(self.holes.iter()) {
            for i in 0..l.len() {
                if seg_dist(p, l[i], l[(i + 1) % l.len()]) < self.margin - 1e-9 {
                    return false;
                }
            }
        }
        true
    }
}

impl Fit for PolyArea {
    fn verdict(&mut self, pts: &[P2]) -> V {
        if pts.iter().all(|p| self.fits_pt(*p)) {
            V::Whole
        } else {
            V::Out
        }
    }
}

/// An area (explicit) that holds whole cells, then the face that may trim them.
struct Both<'a> {
    area: &'a mut PolyArea,
    face: &'a mut dyn Fit,
}

impl<'a> Fit for Both<'a> {
    fn verdict(&mut self, pts: &[P2]) -> V {
        if self.area.verdict(pts) == V::Out {
            return V::Out;
        }
        self.face.verdict(pts)
    }
}

/// `keepPartial`: how to judge cells that meet the edge of the face.
struct PartialCfg {
    /// Thinnest wall allowed between a whole cell and an edge, and the side of the smallest piece of a cut cell (mm).
    web: f64,
    /// The margin of the grid: a cell that keeps it from the edge is cut whole, as without `keepPartial`.
    margin: f64,
    /// Smallest area of a cut cell worth keeping (mm^2).
    min_area: f64,
    /// The face's boundary in the face's 2D frame.
    bound2: Vec<(P2, P2)>,
}

/// The face itself: samples inside it and `margin` clear of its edges.
struct FaceArea<'a> {
    body: &'a Body,
    fid: FaceId,
    to3: &'a dyn Fn(P2) -> Vec3,
    bound: &'a [(Vec3, Vec3)],
    margin: f64,
    cache: LoopCache,
    partial: Option<PartialCfg>,
    /// The face's boundary in its 2D frame, for the whole-cell touch test (empty where not used).
    bound2: Vec<(P2, P2)>,
}

impl<'a> FaceArea<'a> {
    fn is_in(&mut self, p: P2) -> bool {
        point_in_face_cached(self.body, self.fid, (self.to3)(p), 1e-6, &mut self.cache) == Where::In
    }

    /// Judge a cell by the face edge it meets (`keepPartial`).
    fn partial_verdict(&mut self, pts: &[P2]) -> V {
        let (wall, min_area) = {
            let pc = self.partial.as_ref().unwrap();
            (pc.web.min(pc.margin), pc.min_area)
        };
        // a cell that only touches the face outline (an exact fit) is inside, not crossing: judge the crossing on a copy shrunk a hair
        let full = pts;
        let cen = {
            let n = full.len() as f64;
            [full.iter().map(|p| p[0]).sum::<f64>() / n, full.iter().map(|p| p[1]).sum::<f64>() / n]
        };
        let shrunk: Vec<P2> = full.iter().map(|p| [cen[0] + (p[0] - cen[0]) * (1.0 - 1e-4), cen[1] + (p[1] - cen[1]) * (1.0 - 1e-4)]).collect();
        let pts: &[P2] = &shrunk;
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in pts {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        // does any piece of the face boundary touch the cell?
        let touches = {
            let pc = self.partial.as_ref().unwrap();
            pc.bound2.iter().any(|(a, b)| {
                if a[0].max(b[0]) < lo[0] || a[0].min(b[0]) > hi[0] || a[1].max(b[1]) < lo[1] || a[1].min(b[1]) > hi[1] {
                    return false;
                }
                in_poly(*a, pts) || in_poly(*b, pts) || (0..pts.len()).any(|i| segs_cross(*a, *b, pts[i], pts[(i + 1) % pts.len()]))
            })
        };
        if !touches {
            // wholly inside the face (or a hole), or wholly outside it
            let c = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
            let inside = self.is_in(pts[0]) && self.is_in(c);
            if !inside {
                return V::Out;
            }
            let pc = self.partial.as_ref().unwrap();
            // every cell whole mode cuts stays whole; a cell flush with the outline counts as an exact fit
            let clear = full.iter().map(|p| pc.bound2.iter().map(|(a, b)| seg_dist(*p, *a, *b)).fold(f64::INFINITY, f64::min)).fold(f64::INFINITY, f64::min);
            return if clear >= wall - 1e-9 || clear < 1e-3 { V::Whole } else { V::Sliver };
        }
        // crossing: the area of the cell that lies on the face, by sampling
        let nx = (((hi[0] - lo[0]) / 0.25).ceil() as usize).clamp(12, 48);
        let ny = (((hi[1] - lo[1]) / 0.25).ceil() as usize).clamp(12, 48);
        let (dx, dy) = ((hi[0] - lo[0]) / nx as f64, (hi[1] - lo[1]) / ny as f64);
        let mut hit = 0usize;
        for a in 0..nx {
            for b in 0..ny {
                let p = [lo[0] + (a as f64 + 0.5) * dx, lo[1] + (b as f64 + 0.5) * dy];
                if in_poly(p, pts) && self.is_in(p) {
                    hit += 1;
                }
            }
        }
        let area = hit as f64 * dx * dy;
        if area >= min_area {
            V::Partial
        } else if hit == 0 {
            V::Out
        } else {
            V::Sliver
        }
    }
}

impl<'a> Fit for FaceArea<'a> {
    fn verdict(&mut self, pts: &[P2]) -> V {
        if self.partial.is_some() {
            return self.partial_verdict(pts);
        }
        if self.fits_whole(pts) {
            V::Whole
        } else {
            V::Out
        }
    }
}

impl<'a> FaceArea<'a> {
    fn fits_whole(&mut self, pts: &[P2]) -> bool {
        // the samples can step over a hole or notch smaller than their spacing: a piece of the face boundary that ends inside the
        // cell or crosses its outline (the test `partial_verdict` uses, on a copy shrunk a hair so an exact fit is not a touch) means it is not whole
        if !self.bound2.is_empty() && !pts.is_empty() {
            let n = pts.len() as f64;
            let cen = [pts.iter().map(|p| p[0]).sum::<f64>() / n, pts.iter().map(|p| p[1]).sum::<f64>() / n];
            let sh: Vec<P2> = pts.iter().map(|p| [cen[0] + (p[0] - cen[0]) * (1.0 - 1e-4), cen[1] + (p[1] - cen[1]) * (1.0 - 1e-4)]).collect();
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for p in &sh {
                for k in 0..2 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
            let touches = self.bound2.iter().any(|(a, b)| {
                if a[0].max(b[0]) < lo[0] || a[0].min(b[0]) > hi[0] || a[1].max(b[1]) < lo[1] || a[1].min(b[1]) > hi[1] {
                    return false;
                }
                in_poly(*a, &sh) || in_poly(*b, &sh) || (0..sh.len()).any(|i| segs_cross(*a, *b, sh[i], sh[(i + 1) % sh.len()]))
            });
            if touches {
                return false;
            }
        }
        for p in pts {
            let q = (self.to3)(*p);
            if self.margin > 0.0 {
                for (a, b) in self.bound {
                    if seg3_dist(q, *a, *b) < self.margin - 1e-9 {
                        return false;
                    }
                }
            }
            if point_in_face_cached(self.body, self.fid, q, 1e-6, &mut self.cache) != Where::In {
                return false;
            }
        }
        true
    }
}

fn seg3_dist(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    let l2 = d.dot(d);
    let t = if l2 > 0.0 { ((p - a).dot(d) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p - (a + d * t)).len()
}

struct Plan {
    cells: Vec<CellAt>,
    columns: usize,
    rows: usize,
    pitch: P2,
    /// Cells cut to the face edge, and candidates left out as slivers (both 0 without `keepPartial`).
    partial: usize,
    dropped: usize,
}

/// The pitch check: the walls between a cell and each of its neighbours.
fn check_gap(spec: &Spec, pitch: P2) -> Result<(), FeatureError> {
    let base = local_points(&spec.shape);
    // the neighbours the lattice has: a staggered one has none straight along a row
    let offs: Vec<P2> = if spec.stagger {
        vec![[0.0, pitch[1]], [pitch[0], 0.5 * pitch[1]], [pitch[0], -0.5 * pitch[1]], [2.0 * pitch[0], 0.0]]
    } else {
        vec![[pitch[0], 0.0], [0.0, pitch[1]], [pitch[0], pitch[1]], [pitch[0], -pitch[1]]]
    };
    let mut gap = f64::INFINITY;
    for o in offs {
        let moved: Vec<P2> = base.iter().map(|p| [p[0] + o[0], p[1] + o[1]]).collect();
        gap = gap.min(poly_gap(&base, &moved));
    }
    let (bw, bh) = spec.shape.bbox();
    let err = |code: &str| FeatureError::new(code).with("gap", n(gap)).with("pitch", Json::Arr(vec![n(pitch[0]), n(pitch[1])])).with("size", Json::Arr(vec![n(bw), n(bh)]));
    if gap <= 1e-6 {
        return Err(err(CELL_GRID_CELLS_OVERLAP));
    }
    if gap < MIN_WEB {
        return Err(err(CELL_GRID_WEB_TOO_THIN).with("min", n(MIN_WEB)));
    }
    Ok(())
}

/// Lay the grid. `window`: radius about `grid.c` that holds the whole area. `ring`: the column count of a full turn.
fn plan(spec: &Spec, grid: Grid, window: f64, ring: Option<usize>, fit: &mut dyn Fit) -> Result<Plan, FeatureError> {
    let local = local_points(&spec.shape);
    let cell_pts = |c: P2| -> Vec<P2> {
        local
            .iter()
            .map(|p| {
                let r = rot(*p, grid.ang);
                [c[0] + r[0], c[1] + r[1]]
            })
            .collect()
    };
    let span = |cnt: usize| -> (i64, f64) {
        if cnt % 2 == 1 {
            (-((cnt as i64 - 1) / 2), 0.0)
        } else {
            (-(cnt as i64 / 2), 0.5)
        }
    };
    if let Some((rows, cols)) = spec.counts {
        if rows * cols > MAX_CELLS {
            return Err(FeatureError::new(CELL_GRID_TOO_MANY).with("count", n((rows * cols) as f64)).with("max", n(MAX_CELLS as f64)));
        }
        let ((j0, cp), (i0, rp)) = (span(cols), span(rows));
        let mut cells = vec![];
        let mut out = 0usize;
        let mut dropped = 0usize;
        for i in 0..rows as i64 {
            for j in 0..cols as i64 {
                let (jj, ii) = (j0 + j, i0 + i);
                let c = grid.at(jj, ii, cp, rp);
                match fit.verdict(&cell_pts(c)) {
                    V::Whole => cells.push(CellAt { j: jj, i: ii, c, partial: false }),
                    V::Partial => cells.push(CellAt { j: jj, i: ii, c, partial: true }),
                    V::Sliver => dropped += 1,
                    V::Out => out += 1,
                }
            }
        }
        if spec.keep_partial {
            if cells.is_empty() {
                return Err(FeatureError::new(CELL_GRID_EMPTY));
            }
        } else if out > 0 {
            return Err(FeatureError::new(CELL_GRID_OUTSIDE_FACE).with("cells", n(out as f64)));
        }
        let partial = cells.iter().filter(|c| c.partial).count();
        return Ok(Plan { cells, columns: cols, rows, pitch: grid.pitch, partial, dropped });
    }
    let reach = window + spec.shape.reach();
    let jm = (reach / grid.pitch[0]).ceil() as i64 + 2;
    let im = (reach / grid.pitch[1]).ceil() as i64 + 2;
    if (2 * jm + 1) as f64 * (2 * im + 1) as f64 > 400_000.0 {
        return Err(FeatureError::new(CELL_GRID_TOO_MANY).with("count", n((2 * jm + 1) as f64 * (2 * im + 1) as f64)).with("max", n(MAX_CELLS as f64)));
    }
    let options: Vec<(f64, f64)> = if ring.is_some() { vec![(0.5, 0.0), (0.5, 0.5)] } else { vec![(0.0, 0.0), (0.5, 0.0), (0.0, 0.5), (0.5, 0.5)] };
    let mut best: Option<(Vec<CellAt>, usize)> = None;
    for (cp, rp) in options {
        let mut cells = vec![];
        let mut dropped = 0usize;
        let jr: Vec<i64> = match ring {
            Some(cols) => (-(cols as i64 / 2)..(cols as i64 - cols as i64 / 2)).collect(),
            None => (-jm..=jm).collect(),
        };
        'cols: for &j in &jr {
            for i in -im..=im {
                if ck_core::budget::poll() {
                    return Err(failed("the time limit ran out while the grid was laid"));
                }
                let c = grid.at(j, i, cp, rp);
                if (c[0] - grid.c[0]).hypot(c[1] - grid.c[1]) > reach + grid.pitch[0].max(grid.pitch[1]) && ring.is_none() {
                    continue;
                }
                match fit.verdict(&cell_pts(c)) {
                    v @ (V::Whole | V::Partial) => {
                        cells.push(CellAt { j, i, c, partial: v == V::Partial });
                        if cells.len() > MAX_CELLS {
                            break 'cols;
                        }
                    }
                    V::Sliver => dropped += 1,
                    V::Out => {}
                }
            }
        }
        if best.as_ref().map_or(true, |b| cells.len() > b.0.len()) {
            best = Some((cells, dropped));
        }
    }
    let (mut cells, dropped) = best.unwrap_or_default();
    if cells.is_empty() {
        return Err(FeatureError::new(CELL_GRID_EMPTY));
    }
    if cells.len() > MAX_CELLS {
        return Err(FeatureError::new(CELL_GRID_TOO_MANY).with("count", n(cells.len() as f64)).with("max", n(MAX_CELLS as f64)));
    }
    cells.sort_by_key(|c| (c.i, c.j));
    let cols = cells.iter().map(|c| c.j).collect::<std::collections::BTreeSet<_>>().len();
    let rows = cells.iter().map(|c| c.i).collect::<std::collections::BTreeSet<_>>().len();
    let partial = cells.iter().filter(|c| c.partial).count();
    Ok(Plan { cells, columns: cols, rows, pitch: grid.pitch, partial, dropped })
}

fn region_of(plan: &Plan, spec: &Spec) -> Profile {
    let regions: Vec<ProfileRegion> = plan
        .cells
        .iter()
        .map(|c| ProfileRegion { outer: cell_loop(&spec.shape, c.c, spec.angle, &format!("c{}r{}", tag_num(c.j), tag_num(c.i))), holes: vec![] })
        .collect();
    Profile::new(Frame { o: Vec3::new(0.0, 0.0, 0.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 1.0, 0.0), z: Vec3::new(0.0, 0.0, 1.0) }, regions)
}

// ------------------------------------------------------------------------------------------------------ exec

fn face_boundary(body: &Body, fid: FaceId) -> Vec<(Vec3, Vec3)> {
    let mut out = vec![];
    for e in body.face_edges(fid) {
        if body.is_seam(e) {
            continue;
        }
        let pts = body.sample_edge(e, 0.01);
        for w in pts.windows(2) {
            out.push((w[0], w[1]));
        }
    }
    out
}

fn marker(state: &mut RegenState, f: &Feature, plan: &Plan, spec: &Spec, surface: &str) {
    state.result.markers.retain(|m| m.as_arr().and_then(|a| a.first()).and_then(|x| x.as_str()) != Some(f.id.as_str()));
    let mut m = vec![
        ("cells".to_string(), n(plan.cells.len() as f64)),
        ("columns".into(), n(plan.columns as f64)),
        ("rows".into(), n(plan.rows as f64)),
        ("pitch".into(), Json::Arr(vec![n(plan.pitch[0]), n(plan.pitch[1])])),
        ("shape".into(), s(spec.shape.name())),
        ("surface".into(), s(surface)),
    ];
    if spec.keep_partial {
        m.push(("partialCells".into(), n(plan.partial as f64)));
        m.push(("droppedSlivers".into(), n(plan.dropped as f64)));
    }
    state.result.markers.push(Json::Arr(vec![s(&f.id), Json::Obj(m)]));
}

pub fn exec_cell_grid(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let Some(before) = br.body.clone() else { return Err(crate::messages::no_body()) };
    let spec = parse(state, f)?;
    let face_name = match f.raw.get("face") {
        Some(Json::Str(n)) => n.clone(),
        Some(o @ Json::Obj(_)) => o.get_str("face").unwrap_or("").to_string(),
        _ => return Err(FeatureError::new(codes::MISSING_REFERENCE).with("field", s("face"))),
    };
    let (fid, _) = extrude::resolve_face(&before, &face_name, None)
        .ok_or_else(|| FeatureError::new(codes::MISSING_REFERENCE).with("field", s("face")).with("name", s(&face_name)))?;
    check_gap(&spec, spec.pitch)?;
    let surf = before.face(fid).surface.clone();
    match surf {
        Surface::Plane { frame } => flat(br, state, f, &before, fid, &face_name, frame, &spec),
        Surface::Cylinder { frame, r } => wrapped(br, state, f, &before, fid, &face_name, frame, r, &spec),
        o => Err(FeatureError::new(CELL_GRID_FACE_UNSUPPORTED).with("faceKind", s(ck_topo::body::wire_kind(&o)))),
    }
}

fn finish(br: &mut Brep, before: Body, issues_before: usize) -> Result<(), FeatureError> {
    let after = br.body.as_ref().unwrap();
    if ck_check::validate(after, 1e-6).len() > issues_before {
        br.body = Some(before);
        return Err(failed("the cut produced an invalid solid"));
    }
    if after.num_lumps() != before.num_lumps() {
        br.body = Some(before);
        return Err(failed("the cells split the body in pieces"));
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn flat(br: &mut Brep, state: &mut RegenState, f: &Feature, before: &Body, fid: FaceId, face_name: &str, pf: Frame, spec: &Spec) -> Result<(), FeatureError> {
    let nrm = before.outward_normal(fid, 0.0, 0.0).normalize();
    // the cut goes against the outward normal: x along the face's x, z = -normal
    let x = (pf.x - nrm * pf.x.dot(nrm)).normalize();
    let z = -nrm;
    let fr = Frame { o: pf.o, x, y: z.cross(x), z };
    let to2 = |p: Vec3| -> P2 { [(p - fr.o).dot(fr.x), (p - fr.o).dot(fr.y)] };
    let to3 = move |p: P2| -> Vec3 { fr.o + fr.x * p[0] + fr.y * p[1] };
    let bound = face_boundary(before, fid);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for (a, b) in &bound {
        for p in [to2(*a), to2(*b)] {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    if !lo[0].is_finite() {
        return Err(failed("the face has no boundary to place cells in"));
    }
    let fc = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let (fw, fh) = (hi[0] - lo[0], hi[1] - lo[1]);
    // the area and the lattice centre
    let rect_poly = |c: P2, w: f64, h: f64| -> Vec<P2> { vec![[c[0] - w / 2.0, c[1] - h / 2.0], [c[0] + w / 2.0, c[1] - h / 2.0], [c[0] + w / 2.0, c[1] + h / 2.0], [c[0] - w / 2.0, c[1] + h / 2.0]] };
    let mut explicit: Option<PolyArea> = None;
    let (centre, window);
    match &spec.area {
        AreaSpec::Face => {
            centre = fc;
            window = 0.5 * fw.hypot(fh);
        }
        AreaSpec::Rect { width, height, offset } => {
            let (w, h) = (width.unwrap_or(fw), height.unwrap_or(fh));
            centre = [fc[0] + offset[0], fc[1] + offset[1]];
            window = 0.5 * w.hypot(h);
            explicit = Some(PolyArea { outer: vec![rect_poly(centre, w, h)], holes: vec![], margin: spec.margin });
        }
        AreaSpec::Sketch { id } => {
            let sk = state.sketch(id).ok_or_else(|| FeatureError::new(codes::MISSING_SKETCH))?.clone();
            extrude::finite_points(&sk)?;
            let prof = extrude::selected_profile_by(&sk, f, "profiles")?;
            let sf = prof.frame;
            if sf.z.cross(fr.z).len() > 1e-6 {
                return Err(bad("sketch", "the sketch plane must be parallel to the face"));
            }
            let lp = |l: &ProfileLoop| -> Vec<P2> { loop_points(l).into_iter().map(|p| to2(sf.o + sf.x * p[0] + sf.y * p[1])).collect() };
            let (mut outer, mut holes) = (vec![], vec![]);
            for r in &prof.regions {
                outer.push(lp(&r.outer));
                holes.extend(r.holes.iter().map(lp));
            }
            let (mut l2, mut h2) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for p in outer.iter().flatten() {
                for k in 0..2 {
                    l2[k] = l2[k].min(p[k]);
                    h2[k] = h2[k].max(p[k]);
                }
            }
            centre = [(l2[0] + h2[0]) / 2.0, (l2[1] + h2[1]) / 2.0];
            window = 0.5 * (h2[0] - l2[0]).hypot(h2[1] - l2[1]);
            explicit = Some(PolyArea { outer, holes, margin: spec.margin });
        }
    }
    let grid = Grid { pitch: spec.pitch, stagger: spec.stagger, ang: spec.angle, c: centre };
    let to3b: &dyn Fn(P2) -> Vec3 = &to3;
    let plan_ = {
        let partial = spec.keep_partial.then(|| PartialCfg { web: spec.web, margin: spec.margin, min_area: (spec.web * spec.web).max(0.25), bound2: bound.iter().map(|(a, b)| (to2(*a), to2(*b))).collect() });
        let mut face_fit = FaceArea { body: before, fid, to3: to3b, bound: &bound, margin: if explicit.is_some() { 0.0 } else { spec.margin }, cache: LoopCache::default(), partial, bound2: bound.iter().map(|(a, b)| (to2(*a), to2(*b))).collect() };
        match explicit.as_mut() {
            None => plan(spec, grid, window, None, &mut face_fit)?,
            Some(area) if spec.keep_partial => plan(spec, grid, window, None, &mut Both { area, face: &mut face_fit })?,
            Some(area) => {
                let p = plan(spec, grid, window, None, area)?;
                // every cell of the area must be on the face
                let local = local_points(&spec.shape);
                let mut off = 0usize;
                for c in &p.cells {
                    let pts: Vec<P2> = local
                        .iter()
                        .map(|q| {
                            let r = rot(*q, spec.angle);
                            [c.c[0] + r[0], c.c[1] + r[1]]
                        })
                        .collect();
                    if !face_fit.fits(&pts) {
                        off += 1;
                    }
                }
                if off > 0 {
                    return Err(FeatureError::new(CELL_GRID_OUTSIDE_FACE).with("cells", n(off as f64)));
                }
                p
            }
        }
    };
    // the tool
    let mut profile = region_of(&plan_, spec);
    profile.frame = fr;
    let profile = profile.normalized();
    let len = match spec.depth {
        Some(d) => d,
        None => extrude::through_len(fr.o, before),
    };
    let body = ck_topo::make::extrude(&f.id, &profile, ExtrudeOpts::blind(len)).map_err(|e| failed(&e))?;
    let issues_before = ck_check::validate(before, 1e-6).len();
    if let Err(e) = br.apply_feature(f, Tool { body, combine: Combine::Cut, recipe: None }, Some(face_name)) {
        br.body = Some(before.clone());
        return Err(e);
    }
    finish(br, before.clone(), issues_before)?;
    marker(state, f, &plan_, spec, "plane");
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn wrapped(br: &mut Brep, state: &mut RegenState, f: &Feature, before: &Body, fid: FaceId, face_name: &str, cf: Frame, r: f64, spec: &Spec) -> Result<(), FeatureError> {
    if spec.keep_partial {
        return Err(bad("keepPartial", "a grid round a cylinder wall cuts whole cells only; set keepPartial to false or pick a flat face"));
    }
    if matches!(spec.area, AreaSpec::Sketch { .. }) {
        return Err(bad("sketch", "round a cylinder the area is given by area {width, height, offset}; a sketch outline works on flat faces"));
    }
    let outside = before.outward_normal(fid, 0.0, 0.0).dot(cf.x) > 0.0;
    let sgn = if outside { 1.0 } else { -1.0 };
    let circ = TAU * r;
    let bound = face_boundary(before, fid);
    // u: arc length from the frame's x axis about its z axis; v: along z from the frame origin
    let to3 = move |p: P2| -> Vec3 {
        let th = p[0] / r;
        cf.o + cf.z * p[1] + (cf.x * th.cos() + cf.y * th.sin()) * r
    };
    let (mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY);
    for (a, b) in &bound {
        for p in [a, b] {
            let v = (*p - cf.o).dot(cf.z);
            v0 = v0.min(v);
            v1 = v1.max(v);
        }
    }
    if !v0.is_finite() {
        return Err(failed("the face has no ends to place cells between"));
    }
    // where the face's seam runs (the ring puts it between two columns)
    let seam_u = before
        .face_edges(fid)
        .into_iter()
        .find(|e| before.is_seam(*e))
        .and_then(|e| before.sample_edge(e, 0.05).first().copied())
        .map_or(0.0, |p| {
            let d = p - cf.o;
            d.dot(cf.y).atan2(d.dot(cf.x)) * r
        });
    let (width, height, offset) = match &spec.area {
        AreaSpec::Rect { width, height, offset } => (*width, *height, *offset),
        _ => (None, None, [0.0, 0.0]),
    };
    let h = height.unwrap_or(v1 - v0);
    let vc = 0.5 * (v0 + v1) + offset[1];
    let ring_w = width.map_or(true, |w| w >= circ * (1.0 - 1e-9));
    let ring = ring_w && spec.counts.is_none();
    let mut pitch = spec.pitch;
    let mut ring_cols = None;
    let mut ring_angle = spec.angle;
    let centre;
    if ring {
        // the whole-turn lattice is point-symmetric (and so are all the cells), so a turn of 180 or 360 degrees leaves it as it is;
        // any other turn would put a cell across the seam
        let half_turns = spec.angle / PI;
        if (half_turns - half_turns.round()).abs() > 1e-9 {
            return Err(bad("angle", "a ring that goes all the way round can only be turned by a multiple of 180 degrees; give the area a width, or use an angle of 0, 180 or 360"));
        }
        ring_angle = 0.0;
        let mut cols = (circ / pitch[0]).floor() as usize;
        if spec.stagger && cols % 2 == 1 {
            cols -= 1;
        }
        if cols < 2 {
            return Err(FeatureError::new(CELL_GRID_EMPTY));
        }
        pitch[0] = circ / cols as f64;
        ring_cols = Some(cols);
        centre = [seam_u, vc];
    } else {
        centre = [offset[0], vc];
    }
    let spec2 = Spec { pitch, angle: ring_angle, ..spec.clone() };
    check_gap(&spec2, pitch)?;
    let grid = Grid { pitch, stagger: spec.stagger, ang: ring_angle, c: centre };
    let half_w = if ring { 8.0 * circ } else { width.unwrap_or(circ) / 2.0 };
    let mut area = PolyArea { outer: vec![vec![[centre[0] - half_w, vc - h / 2.0], [centre[0] + half_w, vc - h / 2.0], [centre[0] + half_w, vc + h / 2.0], [centre[0] - half_w, vc + h / 2.0]]], holes: vec![], margin: spec.margin };
    let to3b: &dyn Fn(P2) -> Vec3 = &to3;
    let mut face_fit = FaceArea { body: before, fid, to3: to3b, bound: &bound, margin: 0.0, cache: LoopCache::default(), partial: None, bound2: vec![] };
    struct Both<'a, 'b> {
        a: &'b mut PolyArea,
        f: &'b mut FaceArea<'a>,
        face_only_margin: bool,
    }
    impl<'a, 'b> Fit for Both<'a, 'b> {
        fn verdict(&mut self, pts: &[P2]) -> V {
            if self.a.fits(pts) && self.f.fits(pts) {
                V::Whole
            } else {
                V::Out
            }
        }
    }
    // the face's own ends count too (the ends of a cylinder are edges the area's margin is measured from)
    face_fit.margin = if matches!(spec.area, AreaSpec::Face) { spec.margin } else { 0.0 };
    let window = 0.5 * (if ring { circ } else { width.unwrap_or(circ) }).hypot(h);
    let plan_ = {
        let mut both = Both { a: &mut area, f: &mut face_fit, face_only_margin: false };
        let _ = both.face_only_margin;
        plan(&spec2, grid, window, ring_cols, &mut both)?
    };
    // the cells in the wrap's profile frame: x_p = s * sgn * u, y_p = s * v
    let a_c = {
        let big = [cf.z.x, cf.z.y, cf.z.z].iter().cloned().fold(0.0f64, |m, c| if c.abs() > m.abs() { c } else { m });
        if big < 0.0 {
            -cf.z
        } else {
            cf.z
        }
    };
    let sdir = a_c.dot(cf.z).signum();
    let nrm = cf.x;
    let sk_frame = Frame { o: cf.o + nrm * r, x: a_c.cross(nrm), y: a_c, z: nrm };
    let mut regions = vec![];
    for c in &plan_.cells {
        // build the loop in (u, v) then map its points
        let lp = cell_loop(&spec.shape, c.c, ring_angle, &format!("c{}r{}", tag_num(c.j), tag_num(c.i)));
        regions.push(ProfileRegion { outer: map_loop(&lp, sdir * sgn, sdir), holes: vec![] });
    }
    let profile = Profile::new(sk_frame, regions);
    // depth
    let depth = match spec.depth {
        Some(d) => d,
        None => through_depth(before, &plan_, &cf, r, sgn)?,
    };
    let p = wrap::Params { cut: true, depth, along: 0.0, around: 0.0, rotation: 0.0, taper: 0.0, flip: false, tol: 0.001 };
    match wrap::wrap_core(br, state, f, &p, sk_frame, profile, &WrapOpts { through_warning: false, marker: false }) {
        Ok(()) => {}
        Err(e) => return Err(map_wrap_error(e)),
    }
    let _ = face_name;
    marker(state, f, &plan_, spec, "cylinder");
    Ok(())
}

/// A loop with every point `(u, v)` sent to `(kx u, ky v)` (a mirror when one factor is negative).
fn map_loop(l: &ProfileLoop, kx: f64, ky: f64) -> ProfileLoop {
    use ck_geom::curve2::Curve2;
    let mp = |p: Vec2| Vec2::new(kx * p.x, ky * p.y);
    let segs = l
        .segs
        .iter()
        .map(|sg| match &sg.curve {
            Curve2::Circle { c, r, .. } if sg.t1 - sg.t0 >= TAU - 1e-9 => ProfileSeg::circle(&sg.tag, mp(*c), *r),
            Curve2::Circle { c, .. } => {
                let (a, b) = (sg.start(), sg.end());
                let (a, b) = if kx * ky < 0.0 { (mp(b), mp(a)) } else { (mp(a), mp(b)) };
                ProfileSeg::arc(&sg.tag, mp(*c), a, b)
            }
            _ => ProfileSeg::line(&sg.tag, mp(sg.start()), mp(sg.end())),
        })
        .collect();
    ProfileLoop::new(segs)
}

fn through_depth(before: &Body, plan_: &Plan, cf: &Frame, r: f64, sgn: f64) -> Result<f64, FeatureError> {
    let solid = Solid::new(before, 1e-6);
    let dir = |u: f64| cf.x * (u / r).cos() + cf.y * (u / r).sin();
    let n = plan_.cells.len();
    let picks: Vec<&CellAt> = [0, n / 4, n / 2, 3 * n / 4, n - 1].iter().map(|k| &plan_.cells[*k]).collect();
    let mut wall = 0.0f64;
    for c in picks {
        let at = |d: f64| cf.o + cf.z * c.c[1] + dir(c.c[0]) * (r - sgn * d);
        let mut prev = 0.0;
        let mut found = None;
        for k in 1..=64 {
            let d = 0.95 * r * k as f64 / 64.0;
            if solid.classify(at(d), dir(c.c[0])) == Class::Out {
                found = Some((prev, d));
                break;
            }
            prev = d;
        }
        let Some((mut lo, mut hi)) = found else {
            return Err(FeatureError::new(CELL_GRID_SOLID));
        };
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if solid.classify(at(mid), dir(c.c[0])) == Class::Out {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        wall = wall.max(hi);
    }
    Ok((wall * 1.15).max(wall + 0.1).min(0.94 * r))
}

fn map_wrap_error(e: FeatureError) -> FeatureError {
    match e.code.as_str() {
        wrap::WRAP_PROFILE_OFF_FACE | wrap::WRAP_PROFILE_TOO_WIDE => FeatureError::new(CELL_GRID_OUTSIDE_FACE).with("cells", n(0.0)),
        wrap::WRAP_DEPTH_TOO_LARGE => failed("the depth reaches the axis of the cylinder"),
        wrap::WRAP_PROFILES_OVERLAP => FeatureError::new(CELL_GRID_CELLS_OVERLAP),
        super::wrap_tool::WRAP_TOOL_INVALID => {
            let d = e.params.iter().find(|(k, _)| k == "detail").and_then(|(_, v)| v.as_str()).unwrap_or("the tool is not valid").to_string();
            failed(&d)
        }
        _ => e,
    }
}
