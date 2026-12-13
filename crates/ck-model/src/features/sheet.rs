//! Sheet metal, stage 1: the sheet model, the bend arithmetic and the flat pattern (docs/sheet-metal.md).
//!
//! The model is plain data in the plane of the base sketch: the outline of the base flange (a CCW polygon), the sheet rule that
//! was active when it was made, and the edge flanges on its edges. Everything the flat pattern needs follows from it
//! analytically, so the unfolded size, the outline loops, the bend lines and the bend table are exact (no mesh, no solver).
//! `sheet_features.rs` builds the folded solid from the same model.
//!
//! Conventions (edge `i` of the outline runs from `A_i` to `A_i+1`; the material lies to its left):
//! * `d_i` is the unit direction of the edge, `m_i = (-d_i.y, d_i.x)` the unit inward normal.
//! * A flange has a bend of inside radius `r` and angle `a` (0 < a < 180, the angle the leg turns through), sheet thickness `t`.
//!   The outer virtual sharp sits `S = (r + t) tan(a/2)` before the first tangent line of the bend. `b` is how far the straight
//!   part of the base stops short of the edge: `S` for `position: inside` (the flange's outer face stays within the outline),
//!   `0` for `outside` (the outline edge is where the bend starts), `S/2` for `middle`.
//! * The bend allowance is `BA = (r + k t) a`. In the flat pattern the bend zone covers `s` in `[b - BA, b]` (`s` = distance
//!   inward from the outline edge, so the flange runs to negative `s`) and the leg `[b - BA - L, b - BA]`; the bend line is the
//!   middle of the zone.
//! * The height is measured from the outer virtual sharp (`height_from: outer`, default) or the inner one (`inner`), along the
//!   leg: `L = height - S` or `height - r tan(a/2)`. `tangent`: `L = height - (r + t) min(1, tan(a/2))` (measured from the
//!   plane through the tangent line of the bend; observed behaviour, equal to `outer` up to 90 degrees).

use ck_json::{Json, Obj};

pub type P = [f64; 2];

pub const EPS: f64 = 1e-9;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReliefShape {
    Notch,
    Round,
    Rectangular,
    Tear,
}

impl ReliefShape {
    pub fn parse(s: &str) -> Option<ReliefShape> {
        Some(match s.trim().to_ascii_lowercase().as_str() {
            "notch" => ReliefShape::Notch,
            "round" => ReliefShape::Round,
            "rectangular" | "rectangle" | "rect" => ReliefShape::Rectangular,
            "tear" => ReliefShape::Tear,
            _ => return None,
        })
    }
    pub fn as_str(self) -> &'static str {
        match self {
            ReliefShape::Notch => "notch",
            ReliefShape::Round => "round",
            ReliefShape::Rectangular => "rectangular",
            ReliefShape::Tear => "tear",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeightFrom {
    Outer,
    Inner,
    Tangent,
}

impl HeightFrom {
    pub fn parse(s: &str) -> Option<HeightFrom> {
        Some(match s.trim().to_ascii_lowercase().as_str() {
            "outer" | "outside" => HeightFrom::Outer,
            "inner" | "inside" => HeightFrom::Inner,
            "tangent" => HeightFrom::Tangent,
            _ => return None,
        })
    }
    pub fn as_str(self) -> &'static str {
        match self {
            HeightFrom::Outer => "outer",
            HeightFrom::Inner => "inner",
            HeightFrom::Tangent => "tangent",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Position {
    Inside,
    Outside,
    Middle,
}

impl Position {
    pub fn parse(s: &str) -> Option<Position> {
        Some(match s.trim().to_ascii_lowercase().as_str() {
            "inside" | "material_inside" => Position::Inside,
            "outside" | "material_outside" => Position::Outside,
            "middle" | "mid" => Position::Middle,
            _ => return None,
        })
    }
    pub fn as_str(self) -> &'static str {
        match self {
            Position::Inside => "inside",
            Position::Outside => "outside",
            Position::Middle => "middle",
        }
    }
}

/// A sheet rule: the stock and the bend and relief defaults. Lengths in mm.
#[derive(Debug, Clone, PartialEq)]
pub struct Rule {
    pub name: String,
    pub thickness: f64,
    pub k_factor: f64,
    pub bend_radius: f64,
    pub relief_width: f64,
    pub relief_depth: f64,
    pub corner_relief: f64,
    pub corner_relief_shape: ReliefShape,
    pub hem_gap: f64,
    pub gap: f64,
    /// Optional bend table: the k-factor by inside radius over thickness (and by bend angle). `k_factor` stays the value
    /// of a rule without one.
    pub bend_table: Option<BendTable>,
    /// The fabrication process (`kind` on the wire): metal bends (the default, every document without `kind`) or printed hinges.
    pub process: Process,
}

/// The fabrication process of a sheet rule (`sheetRules.kind`). The panel tree, the fold transforms, the flat pattern and the
/// exports are shared; only the bend builder differs.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Process {
    /// `metal`: bends with a bend allowance `(r + k t) a`.
    #[default]
    Metal,
    /// `printedHinge`: a plate printed flat and folded along hinge lines (a groove leaves a thin web).
    PrintedHinge(HingeSpec),
}

/// Shape of the groove of a printed hinge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HingeShape {
    /// The web bends round a sharp inside corner (inside radius 0 by default); above it the groove is a V whose faces meet flush
    /// at the target angle.
    VShape,
    /// A living hinge: the web bends round an inside radius of `thickness - hingeThickness` by default (no V above it).
    Round,
}

impl HingeShape {
    pub fn parse(s: &str) -> Option<HingeShape> {
        match s {
            "vShape" => Some(HingeShape::VShape),
            "round" => Some(HingeShape::Round),
            _ => None,
        }
    }
    pub fn as_str(self) -> &'static str {
        match self {
            HingeShape::VShape => "vShape",
            HingeShape::Round => "round",
        }
    }
}

/// The numbers of a printed-hinge rule (lengths in mm).
#[derive(Debug, Clone, PartialEq)]
pub struct HingeSpec {
    /// `hingeThickness`: the web left under the groove.
    pub web: f64,
    pub shape: HingeShape,
    /// `hingeRadius`: inside radius of the web at the target angle (default 0 for `vShape`, `thickness - web` for `round`).
    pub radius: f64,
    /// `minHinge`: the thinnest web the printer makes reliably (a foldability hint below it).
    pub min_web: f64,
    /// `layerHeight`: the print layer height (printability hints).
    pub layer: f64,
}

/// The geometry of one printed hinge of target angle `a` (radians, above 0): the web bends round `radius` with its mid-surface
/// keeping its length, so the zone (the web's flat length) is `w = a (radius + web / 2)`; above the centre of that bend the groove
/// is a V of half-angle `a / 2` on each side, reaching `reach` into each panel at the face the groove opens on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HingeGeo {
    pub w: f64,
    pub radius: f64,
    pub web: f64,
    /// Height of the V: `thickness - web - radius`, at least 0.
    pub v_height: f64,
    /// How far the V reaches into each panel at the face the groove opens on.
    pub reach: f64,
}

impl HingeSpec {
    /// The hinge of plate thickness `t` and target angle `a` (radians, `0 < a <= pi`). `Err`: no groove can make it.
    pub fn geo(&self, t: f64, a: f64) -> Result<HingeGeo, String> {
        let v_height = (t - self.web - self.radius).max(0.0);
        let reach = if v_height <= 0.0 {
            0.0
        } else {
            let half = a * 0.5;
            if half >= std::f64::consts::FRAC_PI_2 - 1e-6 {
                return Err(format!(
                    "a V-groove for {:.1} degrees would be infinitely wide (its faces meet flush only below 180 degrees)",
                    a.to_degrees()
                ));
            }
            v_height * half.tan()
        };
        Ok(HingeGeo { w: a * (self.radius + self.web * 0.5), radius: self.radius, web: self.web, v_height, reach })
    }
}

impl HingeGeo {
    /// Area of the groove's section: the zone above the web, and the two triangles of the V.
    pub fn groove_area(&self, t: f64) -> f64 {
        self.w * (t - self.web) + self.v_height * self.reach
    }
}

/// One row of a bend table: the k-factor for an inside radius of `ratio` x thickness, for bends of `angle` degrees when given.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TableRow {
    pub ratio: f64,
    pub angle: Option<f64>,
    pub k: f64,
}

/// A bend that lies outside the bend table (or between rows that cannot be interpolated).
#[derive(Debug, Clone, PartialEq)]
pub struct KMiss {
    pub ratio: f64,
    pub angle_deg: f64,
    pub detail: String,
}

pub const OUTSIDE_TABLE: &str = "bendOutsideTable";

impl KMiss {
    /// The text a panel-tree step carries as its error (`bendOutsideTable:<ratio>:<angle>:<detail>`).
    pub fn encode(&self) -> String {
        format!("{OUTSIDE_TABLE}:{}:{}:{}", self.ratio, self.angle_deg, self.detail)
    }
    pub fn decode(e: &str) -> Option<KMiss> {
        let rest = e.strip_prefix(OUTSIDE_TABLE)?.strip_prefix(':')?;
        let mut it = rest.splitn(3, ':');
        Some(KMiss { ratio: it.next()?.parse().ok()?, angle_deg: it.next()?.parse().ok()?, detail: it.next()?.to_string() })
    }
}

/// A bend table: rows of `(radius / thickness, [angle], k)`. Either every row names an angle or none does. Without angles
/// k is interpolated linearly in the ratio between the two rows around it; with angles, along the angle inside each ratio
/// and then linearly between the two ratios around the bend's (a ratio that has rows is interpolated only inside the angle
/// range of its own rows). Outside the rows there is no extrapolation: the bend is refused.
#[derive(Debug, Clone, PartialEq)]
pub struct BendTable {
    /// Sorted by ratio, then angle.
    pub rows: Vec<TableRow>,
}

const TABLE_EPS: f64 = 1e-9;

impl BendTable {
    /// Check and sort rows. `Err(detail)` for an empty table, a k outside 0..1, a mixed use of angles or a repeated row.
    pub fn new(mut rows: Vec<TableRow>) -> Result<BendTable, String> {
        if rows.is_empty() {
            return Err("the bend table has no rows".into());
        }
        for r in &rows {
            if !(r.ratio.is_finite() && r.ratio > 0.0) {
                return Err(format!("radiusRatio {} must be above 0", r.ratio));
            }
            if !(0.0..=1.0).contains(&r.k) {
                return Err(format!("k {} is outside 0..1", r.k));
            }
            if let Some(a) = r.angle {
                if !(a > 0.0 && a <= 180.0) {
                    return Err(format!("angle {a} is outside 0..180 degrees"));
                }
            }
        }
        if rows.iter().any(|r| r.angle.is_some()) && rows.iter().any(|r| r.angle.is_none()) {
            return Err("give an angle in every row of the bend table, or in none".into());
        }
        rows.sort_by(|a, b| a.ratio.total_cmp(&b.ratio).then(a.angle.unwrap_or(0.0).total_cmp(&b.angle.unwrap_or(0.0))));
        for w in rows.windows(2) {
            if (w[0].ratio - w[1].ratio).abs() < TABLE_EPS && (w[0].angle.unwrap_or(0.0) - w[1].angle.unwrap_or(0.0)).abs() < TABLE_EPS {
                return Err(format!("two rows of the bend table have the radiusRatio {} and the same angle", w[0].ratio));
            }
        }
        Ok(BendTable { rows })
    }

    pub fn has_angles(&self) -> bool {
        self.rows.first().map_or(false, |r| r.angle.is_some())
    }

    fn range_text(&self) -> String {
        let (lo, hi) = (self.rows[0].ratio, self.rows[self.rows.len() - 1].ratio);
        if self.has_angles() {
            let (a0, a1) = self.rows.iter().fold((f64::MAX, f64::MIN), |m, r| (m.0.min(r.angle.unwrap_or(0.0)), m.1.max(r.angle.unwrap_or(0.0))));
            format!("radiusRatio {lo} to {hi}, angle {a0} to {a1} degrees")
        } else {
            format!("radiusRatio {lo} to {hi}")
        }
    }

    /// The k-factor for an inside radius of `ratio` x thickness and a bend of `angle_deg` degrees.
    pub fn k_at(&self, ratio: f64, angle_deg: f64) -> Result<f64, KMiss> {
        let miss = |why: &str| KMiss {
            ratio,
            angle_deg,
            detail: format!("the bend (inside radius / thickness {ratio:.4}, {angle_deg:.4} degrees) {why}; the bend table covers {}", self.range_text()),
        };
        // the distinct ratios, each with its rows
        let mut groups: Vec<(f64, Vec<&TableRow>)> = vec![];
        for r in &self.rows {
            match groups.last_mut() {
                Some(g) if (g.0 - r.ratio).abs() < TABLE_EPS => g.1.push(r),
                _ => groups.push((r.ratio, vec![r])),
            }
        }
        // k of one ratio group at the angle
        let along = |g: &[&TableRow]| -> Option<f64> {
            if g[0].angle.is_none() {
                return Some(g[0].k);
            }
            let (first, last) = (g[0], g[g.len() - 1]);
            let (a0, a1) = (first.angle?, last.angle?);
            if angle_deg < a0 - TABLE_EPS || angle_deg > a1 + TABLE_EPS {
                return None;
            }
            for w in g.windows(2) {
                let (x0, x1) = (w[0].angle?, w[1].angle?);
                if angle_deg <= x1 + TABLE_EPS {
                    let u = if x1 - x0 > TABLE_EPS { ((angle_deg - x0) / (x1 - x0)).clamp(0.0, 1.0) } else { 0.0 };
                    return Some(w[0].k + (w[1].k - w[0].k) * u);
                }
            }
            Some(first.k)
        };
        let (lo, hi) = (groups[0].0, groups[groups.len() - 1].0);
        if ratio < lo - TABLE_EPS || ratio > hi + TABLE_EPS {
            return Err(miss("has a radius outside the table"));
        }
        let at = |gi: usize| along(&groups[gi].1).ok_or_else(|| miss("has an angle outside the rows of its radius"));
        let hi_i = groups.iter().position(|g| g.0 >= ratio - TABLE_EPS).unwrap_or(groups.len() - 1);
        if (groups[hi_i].0 - ratio).abs() < TABLE_EPS || hi_i == 0 {
            return at(hi_i);
        }
        let (k0, k1) = (at(hi_i - 1)?, at(hi_i)?);
        let u = (ratio - groups[hi_i - 1].0) / (groups[hi_i].0 - groups[hi_i - 1].0);
        Ok(k0 + (k1 - k0) * u)
    }

    pub fn to_json(&self) -> Json {
        Json::Arr(
            self.rows
                .iter()
                .map(|r| {
                    let o = Obj::new().put("radiusRatio", r.ratio);
                    let o = match r.angle {
                        Some(a) => o.put("angle", a),
                        None => o,
                    };
                    o.put("k", r.k).build()
                })
                .collect(),
        )
    }
}

/// The k-factor a bend of `radius`, `angle` (radians) and the stock `t` has, from the allowance `(r + k t) a` (the inverse).
pub fn implied_k(allowance: f64, radius: f64, angle: f64, t: f64) -> f64 {
    if angle.abs() < 1e-12 || t.abs() < 1e-12 {
        return 0.0;
    }
    (allowance / angle - radius) / t
}

/// Why a flange chain fails: a height too low for a bend, or a bend outside the bend table.
#[derive(Debug, Clone, PartialEq)]
pub enum ChainErr {
    Height(usize, f64),
    Table(KMiss),
}

/// Thickness of a rule that names none.
pub const DEFAULT_THICKNESS: f64 = 2.5;
/// K-factor of a rule that names none.
pub const DEFAULT_K: f64 = 0.44;

impl Rule {
    /// The defaults for a stock of thickness `t`: bend radius `t`, relief width `t`, relief depth `t/2`, corner relief `4t`,
    /// gap `t`, hem gap 0.01, k-factor 0.44, notch corner.
    pub fn new(name: &str, t: f64) -> Rule {
        Rule {
            name: name.into(),
            thickness: t,
            k_factor: DEFAULT_K,
            bend_radius: t,
            relief_width: t,
            relief_depth: t * 0.5,
            corner_relief: t * 4.0,
            corner_relief_shape: ReliefShape::Notch,
            hem_gap: 0.01,
            gap: t,
            bend_table: None,
            process: Process::Metal,
        }
    }

    /// The printed-hinge numbers of the rule (`None` for metal).
    pub fn hinge(&self) -> Option<&HingeSpec> {
        match &self.process {
            Process::PrintedHinge(h) => Some(h),
            Process::Metal => None,
        }
    }

    /// The k-factor of a bend of inside radius `radius` and `angle` radians: the constant `k_factor`, or from the bend table.
    pub fn k_for(&self, radius: f64, angle: f64) -> Result<f64, KMiss> {
        match &self.bend_table {
            None => Ok(self.k_factor),
            Some(t) => t.k_at(radius / self.thickness, angle.to_degrees()),
        }
    }

    /// [`k_for`](Self::k_for) for a bend that was already checked.
    pub fn k_checked(&self, radius: f64, angle: f64) -> f64 {
        self.k_for(radius, angle).unwrap_or(self.k_factor)
    }

    pub fn to_json(&self) -> Json {
        if let Process::PrintedHinge(h) = &self.process {
            return Obj::new()
                .put("name", self.name.as_str())
                .put("kind", "printedHinge")
                .put("thickness", self.thickness)
                .put("hingeThickness", h.web)
                .put("hingeShape", h.shape.as_str())
                .put("hingeRadius", h.radius)
                .put("minHinge", h.min_web)
                .put("layerHeight", h.layer)
                .build();
        }
        let o = Obj::new()
            .put("name", self.name.as_str())
            .put("thickness", self.thickness)
            .put("kFactor", self.k_factor)
            .put("bendRadius", self.bend_radius)
            .put("reliefWidth", self.relief_width)
            .put("reliefDepth", self.relief_depth)
            .put("cornerRelief", self.corner_relief)
            .put("cornerReliefShape", self.corner_relief_shape.as_str())
            .put("hemGap", self.hem_gap)
            .put("gap", self.gap);
        let o = match &self.bend_table {
            Some(t) => o.put("bendTable", t.to_json()),
            None => o,
        };
        o.build()
    }
}

/// An edge flange on edge `edge` of the base outline.
#[derive(Debug, Clone, PartialEq)]
pub struct Flange {
    /// The `edgeFlange` feature that made it.
    pub feature: String,
    pub edge: usize,
    pub height: f64,
    /// The angle the leg turns through, radians.
    pub angle: f64,
    /// Inside bend radius.
    pub radius: f64,
    pub height_from: HeightFrom,
    pub position: Position,
    /// The flange bends towards the cap face of the base (its `N` side); `false`: towards the face it started from.
    pub up: bool,
    /// Flanges of one feature share a batch (their neighbouring legs are trimmed by the rule's gap).
    pub batch: usize,
    /// Extent of the leg along the edge, measured from the start of the edge. Fixed when the flange is made: a flange
    /// added later next to it trims the bend zone but not the leg.
    pub leg: [f64; 2],
    /// A hem: a 180 degree bend of inside radius `radius` (the hem gap), `height` is the length to the outer face of the hem.
    pub hem: bool,
    /// Further bends on the far edge of the leg (at most [`MAX_THEN`]), each its own angle and height, the radius, height
    /// reference and position of the flange.
    pub then: Vec<Next>,
}

/// Most bends a flange may chain after its first.
pub const MAX_THEN: usize = 16;

/// A further bend of a flange: `flip` turns it the other way from the flange's own bend.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Next {
    pub angle: f64,
    pub height: f64,
    pub flip: bool,
}

/// The arithmetic of one bend.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bend {
    /// `(r + t) tan(a/2)`: from the outer virtual sharp to the tangent line.
    pub setback: f64,
    /// Where the straight part of the base stops, from the outline edge.
    pub b: f64,
    pub allowance: f64,
    /// Length of the straight leg.
    pub leg: f64,
}

/// Bend arithmetic for a flange of the given height. `Err(minimum height)` when the height does not reach the end of the bend.
pub fn bend_of(t: f64, k: f64, r: f64, angle: f64, height: f64, from: HeightFrom, pos: Position) -> Result<Bend, f64> {
    let tn = (angle / 2.0).tan();
    let setback = (r + t) * tn;
    let reach = match from {
        HeightFrom::Outer => setback,
        HeightFrom::Inner => r * tn,
        HeightFrom::Tangent => (r + t) * tn.min(1.0),
    };
    let leg = height - reach;
    if leg < -1e-9 {
        return Err(reach);
    }
    let b = match pos {
        Position::Inside => setback,
        Position::Middle => setback * 0.5,
        Position::Outside => 0.0,
    };
    Ok(Bend { setback, b, allowance: (r + k * t) * angle, leg: leg.max(0.0) })
}

/// Offset of the start of a bend from the edge it hangs on, for the flange's position setting.
pub fn offset_b(setback: f64, pos: Position) -> f64 {
    match pos {
        Position::Inside => setback,
        Position::Middle => setback * 0.5,
        Position::Outside => 0.0,
    }
}

fn reach_of(t: f64, r: f64, angle: f64, from: HeightFrom) -> f64 {
    let tn = (angle / 2.0).tan();
    match from {
        HeightFrom::Outer => (r + t) * tn,
        HeightFrom::Inner => r * tn,
        HeightFrom::Tangent => (r + t) * tn.min(1.0),
    }
}

/// The bends of a flange and of the bends chained after it: for bend `j` the setback, the offset `b` of its start from the
/// edge it hangs on (the first: from the outline edge), the allowance and the straight leg after it. The leg of bend `j` is
/// `height_j - reach_j - b_{j+1}`: the next bend starts `b_{j+1}` before the far edge of the leg, the last leg runs to the
/// end (observed behaviour of the reference). A hem has one bend of 180 degrees, `height` the length to its outer face.
/// `Err((j, minimum height))` when a height does not reach the end of its bend.
#[allow(clippy::too_many_arguments)]
pub fn chain_of(t: f64, k: f64, r: f64, angle: f64, height: f64, from: HeightFrom, pos: Position, hem: bool, then: &[Next]) -> Result<Vec<Bend>, (usize, f64)> {
    if hem {
        let reach = r + t;
        if height < reach - 1e-9 {
            return Err((0, reach));
        }
        return Ok(vec![Bend { setback: reach, b: 0.0, allowance: (r + k * t) * std::f64::consts::PI, leg: (height - reach).max(0.0) }]);
    }
    let n = 1 + then.len();
    let ang = |j: usize| if j == 0 { angle } else { then[j - 1].angle };
    let hgt = |j: usize| if j == 0 { height } else { then[j - 1].height };
    let setback = |j: usize| (r + t) * (ang(j) / 2.0).tan();
    let mut out = vec![];
    for j in 0..n {
        let next_b = if j + 1 < n { offset_b(setback(j + 1), pos) } else { 0.0 };
        let reach = reach_of(t, r, ang(j), from);
        let leg = hgt(j) - reach - next_b;
        if leg < -1e-9 {
            return Err((j, reach + next_b));
        }
        out.push(Bend { setback: setback(j), b: offset_b(setback(j), pos), allowance: (r + k * t) * ang(j), leg: leg.max(0.0) });
    }
    Ok(out)
}

/// [`chain_of`] with the k-factor of every bend taken from the rule (its bend table when it has one). The setbacks and legs
/// do not depend on k, so only the allowances change.
#[allow(clippy::too_many_arguments)]
pub fn chain_in(rule: &Rule, r: f64, angle: f64, height: f64, from: HeightFrom, pos: Position, hem: bool, then: &[Next]) -> Result<Vec<Bend>, ChainErr> {
    let mut ch = chain_of(rule.thickness, rule.k_factor, r, angle, height, from, pos, hem, then).map_err(|(j, min)| ChainErr::Height(j, min))?;
    if rule.bend_table.is_some() {
        for (j, b) in ch.iter_mut().enumerate() {
            let a = if hem { std::f64::consts::PI } else if j == 0 { angle } else { then[j - 1].angle };
            b.allowance = (r + rule.k_for(r, a).map_err(ChainErr::Table)? * rule.thickness) * a;
        }
    }
    Ok(ch)
}

/// The base flange and what is attached to it.
#[derive(Debug, Clone, PartialEq)]
pub struct Sheet {
    pub base: String,
    pub rule: Rule,
    /// CCW outline of the base in the plane of its sketch.
    pub outline: Vec<P>,
    /// Sketch entity tag of each outline edge.
    pub tags: Vec<String>,
    /// Outline edge `i` is a straight sketch line (a flange needs that); the others are curve samples.
    pub line: Vec<bool>,
    /// Holes of the base, as polylines (copied to the flat pattern).
    pub holes: Vec<Vec<P>>,
    pub flanges: Vec<Flange>,
    /// Folds across the base (exclusive with flanges in stage 2, `sheet_fold.rs`).
    pub folds: Vec<super::sheet_fold::Fold>,
    /// A point inside the panel that stays put when the base is folded.
    pub fold_root: Option<P>,
}

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1]]
}
fn mul(a: P, k: f64) -> P {
    [a[0] * k, a[1] * k]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn len(a: P) -> f64 {
    a[0].hypot(a[1])
}

/// Signed area of a polygon (CCW > 0).
pub fn area(p: &[P]) -> f64 {
    let n = p.len();
    (0..n).map(|i| cross(p[i], p[(i + 1) % n])).sum::<f64>() * 0.5
}

/// Frame of one outline edge.
#[derive(Debug, Clone, Copy)]
pub struct EdgeFrame {
    pub a: P,
    pub b: P,
    pub d: P,
    pub m: P,
    pub len: f64,
}

impl Sheet {
    pub fn thickness(&self) -> f64 {
        self.rule.thickness
    }

    /// Every outline edge is a straight line.
    pub fn straight(&self) -> bool {
        self.line.iter().all(|l| *l)
    }

    pub fn n_edges(&self) -> usize {
        self.outline.len()
    }

    pub fn edge(&self, i: usize) -> EdgeFrame {
        let n = self.outline.len();
        let (a, b) = (self.outline[i], self.outline[(i + 1) % n]);
        let l = len(sub(b, a));
        let d = mul(sub(b, a), 1.0 / l);
        EdgeFrame { a, b, d, m: [-d[1], d[0]], len: l }
    }

    pub fn flange_on(&self, edge: usize) -> Option<&Flange> {
        self.flanges.iter().find(|f| f.edge == edge)
    }

    /// The bend of a flange (heights were checked when it was made).
    pub fn bend(&self, f: &Flange) -> Bend {
        self.chain(f).first().copied().unwrap_or(Bend { setback: 0.0, b: 0.0, allowance: 0.0, leg: 0.0 })
    }

    /// Every bend of the flange: its own, then the chained ones.
    pub fn chain(&self, f: &Flange) -> Vec<Bend> {
        chain_in(&self.rule, f.radius, f.angle, f.height, f.height_from, f.position, f.hem, &f.then).unwrap_or_default()
    }

    /// Where the straight part of the base stops short of edge `i` (0 for an edge without a flange).
    pub fn inset(&self, i: usize) -> f64 {
        self.flange_on(i).map_or(0.0, |f| self.bend(f).b)
    }

    /// The outline of the straight part of the base: every flanged edge moved inward by its `b`, neighbours cut by the
    /// intersections of the moved lines. `q[i]` is the corner at the start of edge `i`.
    pub fn straight_part(&self) -> Vec<P> {
        let n = self.n_edges();
        let line = |i: usize| {
            let e = self.edge(i);
            (add(e.a, mul(e.m, self.inset(i))), e.d)
        };
        (0..n)
            .map(|k| {
                let (p0, d0) = line((k + n - 1) % n);
                let (p1, d1) = line(k);
                let den = cross(d0, d1);
                if den.abs() < 1e-9 {
                    return p1;
                }
                // p0 + d0 s = p1 + d1 u
                let s = cross(sub(p1, p0), d1) / den;
                add(p0, mul(d0, s))
            })
            .collect()
    }

    /// Extent `[x0, x1]` along edge `i` (from its start) of the straight part of the base, i.e. of the bend zone.
    pub fn zone(&self, i: usize, q: &[P]) -> [f64; 2] {
        let e = self.edge(i);
        let n = self.n_edges();
        [dot(sub(q[i], e.a), e.d), dot(sub(q[(i + 1) % n], e.a), e.d)]
    }

    /// Leg extent of a new flange on edge `i`: the zone, with the ends beside a flange of the same batch
    /// (at right angles, both bends 90 degrees) pulled back so that the two legs stay `gap` apart.
    pub fn leg_extent(&self, i: usize, q: &[P]) -> [f64; 2] {
        let me = self.flange_on(i).expect("flange");
        let n = self.n_edges();
        let mut z = self.zone(i, q);
        let e = self.edge(i);
        let right = |a: f64| (a - std::f64::consts::FRAC_PI_2).abs() < 1e-6;
        let trim = |j: usize| -> Option<f64> {
            let o = self.flange_on(j)?;
            let ej = self.edge(j);
            if o.batch != me.batch || !right(o.angle) || !right(me.angle) || dot(e.d, ej.d).abs() > 1e-6 {
                return None;
            }
            // the neighbouring wall's inner face is `b - r` from its edge, the legs keep `gap` between their inner corners
            Some(self.bend(o).b - o.radius + self.rule.gap / std::f64::consts::SQRT_2)
        };
        if let Some(c) = trim((i + n - 1) % n) {
            z[0] = c.min(z[1]);
        }
        if let Some(c) = trim((i + 1) % n) {
            z[1] = (e.len - c).max(z[0]);
        }
        z
    }

    /// Fix the leg extents of the flanges that have none yet (`leg` all zero) once the batch is in.
    pub fn settle_batch(&mut self, batch: usize) {
        let q = self.straight_part();
        let idx: Vec<usize> = (0..self.flanges.len()).filter(|&k| self.flanges[k].batch == batch).collect();
        for k in idx {
            let e = self.flanges[k].edge;
            self.flanges[k].leg = self.leg_extent(e, &q);
        }
    }

    /// The flat pattern.
    pub fn flat_pattern(&self) -> FlatPattern {
        if !self.folds.is_empty() {
            return self.fold_flat_pattern();
        }
        let n = self.n_edges();
        let q = self.straight_part();
        let mut pts: Vec<P> = vec![];
        for i in 0..n {
            let e = self.edge(i);
            let at = |x: f64, s: f64| add(add(e.a, mul(e.d, x)), mul(e.m, s));
            match self.flange_on(i) {
                None => pts.push(q[i]),
                Some(f) => {
                    let ch = self.chain(f);
                    if ch.is_empty() {
                        pts.push(q[i]);
                        continue;
                    }
                    let bd = ch[0];
                    let [x0, x1] = self.zone(i, &q);
                    let [l0, l1] = f.leg;
                    let s1 = bd.b - bd.allowance;
                    let s2 = chain_end(&ch);
                    pts.extend([at(x0, bd.b), at(x0, s1), at(l0, s1), at(l0, s2), at(l1, s2), at(l1, s1), at(x1, s1), at(x1, bd.b)]);
                }
            }
        }
        let mut loops = vec![clean(pts)];
        loops.extend(self.holes.iter().cloned());
        let mut bends = vec![];
        let mut zones = vec![];
        for f in self.flanges.iter() {
            let ch = self.chain(f);
            if ch.is_empty() {
                continue;
            }
            let e = self.edge(f.edge);
            let [x0, x1] = self.zone(f.edge, &q);
            let at = |x: f64, s: f64| add(add(e.a, mul(e.d, x)), mul(e.m, s));
            // `hi` is the side of the zone nearest the edge: the first bend's `b`, then where the leg before ended
            let mut hi = ch[0].b;
            for (j, bd) in ch.iter().enumerate() {
                let (xa, xb) = if j == 0 { (x0, x1) } else { (f.leg[0], f.leg[1]) };
                let lo = hi - bd.allowance;
                let sl = hi - bd.allowance * 0.5;
                let (c0, c1) = (at(xa, lo), at(xb, hi));
                zones.push([c0[0].min(c1[0]), c0[0].max(c1[0]), c0[1].min(c1[1]), c0[1].max(c1[1])]);
                let (up, angle) = if j == 0 { (f.up, f.angle) } else { (f.up ^ f.then[j - 1].flip, f.then[j - 1].angle) };
                bends.push(BendRow {
                    index: bends.len() + 1,
                    up,
                    angle: angle.to_degrees(),
                    included_angle: 180.0 - angle.to_degrees(),
                    radius: f.radius,
                    allowance: bd.allowance,
                    k_factor: implied_k(bd.allowance, f.radius, angle, self.rule.thickness),
                    length: xb - xa,
                    start: at(xa, sl),
                    end: at(xb, sl),
                    feature: f.feature.clone(),
                    edge: f.edge,
                });
                hi = lo - bd.leg;
            }
        }
        FlatPattern::new(&self.rule, loops, bends, zones)
    }
}

/// Where the last leg of a chain ends (`s` inward from the outline edge, negative = beyond it).
pub fn chain_end(ch: &[Bend]) -> f64 {
    let mut s = ch[0].b;
    for bd in ch {
        s -= bd.allowance + bd.leg;
    }
    s
}

/// Drop repeated and collinear points of a closed polygon.
pub fn clean(p: Vec<P>) -> Vec<P> {
    let mut v: Vec<P> = vec![];
    for q in p {
        if v.last().map_or(true, |l| len(sub(q, *l)) > 1e-9) {
            v.push(q);
        }
    }
    while v.len() > 1 && len(sub(v[0], v[v.len() - 1])) <= 1e-9 {
        v.pop();
    }
    loop {
        let n = v.len();
        if n < 4 {
            return v;
        }
        let drop = (0..n).find(|&i| {
            let (a, b, c) = (v[(i + n - 1) % n], v[i], v[(i + 1) % n]);
            let (u, w) = (sub(b, a), sub(c, b));
            cross(u, w).abs() <= 1e-9 * len(u).max(1.0) * len(w).max(1.0)
        });
        match drop {
            Some(i) => {
                v.remove(i);
            }
            None => return v,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct BendRow {
    pub index: usize,
    pub up: bool,
    pub angle: f64,
    pub included_angle: f64,
    pub radius: f64,
    pub allowance: f64,
    /// The k-factor of this bend (the rule's, or from its bend table).
    pub k_factor: f64,
    /// Length of the bend line.
    pub length: f64,
    pub start: P,
    pub end: P,
    pub feature: String,
    pub edge: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FlatPattern {
    pub rule: String,
    pub thickness: f64,
    pub k_factor: f64,
    /// The rule has a bend table: every bend row names its own k.
    pub bend_table: bool,
    /// Width, height (in the plane of the base sketch) and thickness.
    pub size: [f64; 3],
    /// The outer loop first, then the holes.
    pub outline: Vec<Vec<P>>,
    pub bends: Vec<BendRow>,
    /// Bounding box `[xmin, xmax, ymin, ymax]` of each bend zone, in bend order.
    pub zones: Vec<[f64; 4]>,
    /// The body is shown unfolded (`unfold` feature).
    pub unfolded: bool,
    /// A printed-hinge sheet: the bends are hinges, `hinges` holds their grooves (empty and `false` for metal).
    pub printed: bool,
    pub hinges: Vec<HingeRow>,
    /// The exact circles of the loops, parallel to `outline` (a loop without an entry is all lines): only edges that join
    /// recorded samples of a source circle or arc (`Tree::arcs`, the sketched circles and arcs) are listed. The exports write
    /// these as arcs and circles and every other edge as a line: points that merely lie on a circle stay a polygon.
    pub arcs: Vec<Vec<LoopArc>>,
}

/// A run of edges of a flat-pattern loop on one exact circle: edges `from .. from + edges` (round the end of the loop; edge
/// `i` runs from point `i` to point `i + 1`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopArc {
    pub from: usize,
    pub edges: usize,
    pub c: P,
    pub r: f64,
}

impl LoopArc {
    pub fn to_json(&self) -> Json {
        Obj::new().put("from", self.from as f64).put("edges", self.edges as f64).put("center", pt(self.c)).put("radius", self.r).build()
    }
}

/// A printed hinge in the flat pattern (row `bend` of `bends`): its line (the middle of the web), the web and the groove.
#[derive(Debug, Clone, PartialEq)]
pub struct HingeRow {
    pub bend: usize,
    pub feature: String,
    /// Valley: the panels turn towards the face the groove opens on (the cap face of the base).
    pub valley: bool,
    /// Target angle in degrees (above 0).
    pub angle: f64,
    pub start: P,
    pub end: P,
    pub length: f64,
    pub geo: HingeGeo,
    pub shape: HingeShape,
}

impl HingeRow {
    pub fn to_json(&self, t: f64) -> Json {
        let sign = if self.valley { 1.0 } else { -1.0 };
        Obj::new()
            .put("hinge", self.bend as f64)
            .put("role", format!("B{}", self.bend))
            .put("feature", self.feature.as_str())
            .put("direction", if self.valley { "valley" } else { "mountain" })
            .put("angleDeg", sign * self.angle)
            .put("start", pt(self.start))
            .put("end", pt(self.end))
            .put("length", self.length)
            .put("shape", self.shape.as_str())
            .put("webWidth", self.geo.w)
            .put("webThickness", self.geo.web)
            .put("webRadius", self.geo.radius)
            .put("grooveDepth", t - self.geo.web)
            .put("grooveWidth", self.geo.w + 2.0 * self.geo.reach)
            .put("grooveFace", if self.valley { "back" } else { "front" })
            .build()
    }
}

fn pt(p: P) -> Json {
    Json::Arr(vec![Json::Num(p[0]), Json::Num(p[1])])
}

impl FlatPattern {
    /// The flat pattern of an outline (outer loop first), its bends and their zones.
    pub fn new(rule: &Rule, outline: Vec<Vec<P>>, mut bends: Vec<BendRow>, zones: Vec<[f64; 4]>) -> FlatPattern {
        if rule.bend_table.is_none() {
            // exactly the rule's value, not the one implied by the allowance
            for b in &mut bends {
                b.k_factor = rule.k_factor;
            }
        }
        let mut lo = [f64::MAX; 2];
        let mut hi = [f64::MIN; 2];
        for p in &outline[0] {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        FlatPattern {
            rule: rule.name.clone(),
            thickness: rule.thickness,
            k_factor: rule.k_factor,
            bend_table: rule.bend_table.is_some(),
            size: [hi[0] - lo[0], hi[1] - lo[1], rule.thickness],
            outline,
            bends,
            zones,
            unfolded: false,
            printed: false,
            hinges: vec![],
            arcs: vec![],
        }
    }

    /// `arcs` as the wire writes it, when any loop has one.
    fn arcs_json(&self, o: Obj) -> Obj {
        if self.arcs.iter().all(|a| a.is_empty()) {
            return o;
        }
        o.put("arcs", Json::Arr(self.arcs.iter().map(|l| Json::Arr(l.iter().map(|a| a.to_json()).collect())).collect()))
    }

    pub fn to_json(&self) -> Json {
        let bends: Vec<Json> = self
            .bends
            .iter()
            .map(|b| {
                let o = Obj::new()
                    .put("bend", b.index as f64)
                    .put("role", format!("B{}", b.index))
                    .put("feature", b.feature.as_str())
                    .put("direction", if b.up { "up" } else { "down" })
                    .put("angleDeg", b.angle)
                    .put("includedAngleDeg", b.included_angle)
                    .put("radius", b.radius)
                    .put("allowance", b.allowance);
                // the k of each bend, when the rule has a bend table
                let o = if self.bend_table { o.put("kFactor", b.k_factor) } else { o };
                o.put("length", b.length).put("start", pt(b.start)).put("end", pt(b.end)).build()
            })
            .collect();
        if self.printed {
            let o = Obj::new()
                .put("rule", self.rule.as_str())
                .put("process", "printedHinge")
                .put("thickness", self.thickness)
                .put("flatSize", Json::Arr(self.size.iter().map(|v| Json::Num(*v)).collect()))
                .put("outline", Json::Arr(self.outline.iter().map(|l| Json::Arr(l.iter().map(|p| pt(*p)).collect())).collect()))
                .put("bends", Json::Arr(bends))
                .put("bendZones", Json::Arr(self.zones.iter().map(|z| Json::Arr(z.iter().map(|v| Json::Num(*v)).collect())).collect()))
                .put("hinges", Json::Arr(self.hinges.iter().map(|h| h.to_json(self.thickness)).collect()))
                .put("unfolded", self.unfolded);
            return self.arcs_json(o).build();
        }
        let o = Obj::new()
            .put("rule", self.rule.as_str())
            .put("thickness", self.thickness)
            .put("kFactor", self.k_factor)
            .put("flatSize", Json::Arr(self.size.iter().map(|v| Json::Num(*v)).collect()))
            .put("outline", Json::Arr(self.outline.iter().map(|l| Json::Arr(l.iter().map(|p| pt(*p)).collect())).collect()))
            .put("bends", Json::Arr(bends))
            .put("bendZones", Json::Arr(self.zones.iter().map(|z| Json::Arr(z.iter().map(|v| Json::Num(*v)).collect())).collect()))
            .put("unfolded", self.unfolded);
        self.arcs_json(o).build()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9, "{a} vs {b}");
    }

    fn rect(w: f64, h: f64, rule: Rule) -> Sheet {
        Sheet {
            base: "F1".into(),
            rule,
            outline: vec![[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]],
            tags: vec!["e1".into(), "e2".into(), "e3".into(), "e4".into()],
            line: vec![true; 4],
            holes: vec![],
            flanges: vec![],
            folds: vec![],
            fold_root: None,
        }
    }

    fn rule(t: f64, k: f64, r: f64) -> Rule {
        let mut ru = Rule::new("R", t);
        ru.k_factor = k;
        ru.bend_radius = r;
        ru
    }

    fn flange(edge: usize, h: f64, deg: f64, r: f64, batch: usize) -> Flange {
        Flange {
            feature: format!("E{batch}"),
            edge,
            height: h,
            angle: deg.to_radians(),
            radius: r,
            height_from: HeightFrom::Outer,
            position: Position::Inside,
            up: true,
            batch,
            leg: [0.0, 0.0],
            hem: false,
            then: vec![],
        }
    }

    #[test]
    fn rule_defaults() {
        let r = Rule::new("A", 3.0);
        assert_eq!((r.bend_radius, r.relief_width, r.relief_depth, r.corner_relief, r.gap, r.hem_gap, r.k_factor), (3.0, 3.0, 1.5, 12.0, 3.0, 0.01, 0.44));
        assert_eq!(r.corner_relief_shape, ReliefShape::Notch);
    }

    #[test]
    fn allowance_and_setback() {
        let b = bend_of(2.0, 0.44, 2.0, std::f64::consts::FRAC_PI_2, 20.0, HeightFrom::Outer, Position::Inside).unwrap();
        close(b.allowance, 4.523893421169302);
        close(b.setback, 4.0);
        close(b.leg, 16.0);
        close(b.b, 4.0);
        let b = bend_of(2.0, 0.44, 2.0, 45f64.to_radians(), 20.0, HeightFrom::Outer, Position::Inside).unwrap();
        close(b.allowance, 2.261946710584651);
        close(b.setback, 4.0 * (22.5f64).to_radians().tan());
        close(b.leg + b.setback, 20.0);
        let b = bend_of(2.0, 0.44, 2.0, 120f64.to_radians(), 20.0, HeightFrom::Inner, Position::Inside).unwrap();
        close(b.leg + 2.0 * 60f64.to_radians().tan(), 20.0);
        let b = bend_of(2.0, 0.44, 2.0, 120f64.to_radians(), 20.0, HeightFrom::Tangent, Position::Inside).unwrap();
        close(b.leg, 16.0);
        // the height must reach the end of the bend
        match bend_of(2.0, 0.44, 2.0, std::f64::consts::FRAC_PI_2, 3.0, HeightFrom::Outer, Position::Inside) {
            Err(min) => close(min, 4.0),
            Ok(_) => panic!("height 3 must be refused"),
        }
        assert!(bend_of(2.0, 0.44, 2.0, std::f64::consts::FRAC_PI_2, 4.0, HeightFrom::Outer, Position::Inside).is_ok());
    }

    #[test]
    fn chained_legs_and_hem() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let next = |angle: f64, height: f64| Next { angle, height, flip: false };
        let ch = chain_of(2.0, 0.44, 2.0, FRAC_PI_2, 20.0, HeightFrom::Outer, Position::Inside, false, &[next(FRAC_PI_2, 10.0)]).unwrap();
        close(ch[0].leg, 12.0);
        close(ch[1].leg, 6.0);
        // position outside: the next bend starts at the far edge, so the first leg keeps its setback
        let ch = chain_of(2.0, 0.44, 2.0, FRAC_PI_2, 20.0, HeightFrom::Outer, Position::Outside, false, &[next(FRAC_PI_2, 10.0)]).unwrap();
        close(ch[0].leg, 16.0);
        close(ch[0].b, 0.0);
        // the second height must reach its bend
        assert_eq!(chain_of(2.0, 0.44, 2.0, FRAC_PI_2, 20.0, HeightFrom::Outer, Position::Inside, false, &[next(FRAC_PI_2, 3.0)]).unwrap_err().0, 1);
        // hem: leg = length - (gap + t), allowance (gap + k t) pi, no setback
        let h = chain_of(2.0, 0.44, 0.01, PI, 10.0, HeightFrom::Outer, Position::Inside, true, &[]).unwrap();
        close(h[0].leg, 7.99);
        close(h[0].allowance, 2.796017461694916);
        close(h[0].b, 0.0);
        assert!(chain_of(2.0, 0.44, 0.01, PI, 2.0, HeightFrom::Outer, Position::Inside, true, &[]).is_err());
    }

    #[test]
    fn two_flanges_flat_size() {
        let mut s = rect(100.0, 60.0, rule(2.0, 0.44, 2.0));
        s.flanges = vec![flange(0, 20.0, 90.0, 2.0, 1), flange(2, 20.0, 90.0, 2.0, 1)];
        s.settle_batch(1);
        let fp = s.flat_pattern();
        close(fp.size[0], 100.0);
        close(fp.size[1], 93.04778684233861);
        assert_eq!(fp.bends.len(), 2);
        close(fp.bends[0].start[1], 1.7380532894153489);
        close(fp.bends[1].start[1], 58.26194671058465);
        assert!(fp.bends.iter().all(|b| b.up));
        assert_eq!(fp.outline[0].len(), 4);
    }

    #[test]
    fn four_flanges_notch() {
        let mut s = rect(100.0, 60.0, rule(2.0, 0.44, 2.0));
        s.flanges = vec![flange(0, 15.0, 90.0, 2.0, 1), flange(2, 15.0, 90.0, 2.0, 1), flange(3, 15.0, 90.0, 2.0, 1), flange(1, 15.0, 90.0, 2.0, 1)];
        s.settle_batch(1);
        let fp = s.flat_pattern();
        close(fp.size[0], 123.04778684233861);
        close(fp.size[1], 83.04778684233861);
        assert_eq!(fp.outline[0].len(), 28);
        // the legs stop `gap` short of each other: t + gap / sqrt 2 from the outer corner
        let near = |p: P, x: f64, y: f64| (p[0] - x).abs() < 1e-6 && (p[1] - y).abs() < 1e-6;
        assert!(fp.outline[0].iter().any(|p| near(*p, 2.0 + 2.0 / 2f64.sqrt(), -11.523893421169302)));
        close(fp.bends[2].length, 52.0);
    }
}
